/*
 * Copyright (c) 2022-2024 HPMicro
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date         Author          Notes
 * 2024-04-18   HPMicro         Adapt Zephyr 3.4.0
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <string.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/can/transceiver.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/device.h>
#include <zephyr/sys/byteorder.h>

#include "hpm_common.h"
#include "hpm_mcan_drv.h"
#include "hpm_clock_drv.h"

#define HPM_CAN_EXT_FILTER_NUM_MAX (64U)
#define HPM_CAN_STD_FILTER_NUM_MAX (128U)
#define HPM_MCAN_BITRATE_MAX (1000000UL) /* 1Mbps */
#define HPM_MCAN_FD_BITRATE_MAX (8000000UL) /* 8Mbps */

/* Classic CAN layout provides 16 dedicated TX buffers; CAN-FD provides 4. */
#if defined(CONFIG_CAN_FD_MODE)
#define HPM_MCAN_NUM_TX_BUF_ELEMENTS (MCAN_TXBUF_SIZE_CANFD_DEFAULT / 2U)
#else
#define HPM_MCAN_NUM_TX_BUF_ELEMENTS (MCAN_TXBUF_SIZE_CAN_DEFAULT / 2U)
#endif
#define HPM_MCAN_NUM_RX_BUF_ELEMENTS (16U)

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
/* Each controller owns a separate, aligned message RAM slice. */
ATTR_PLACE_AT("AHB_SRAM") __aligned(MCAN_MSG_BUF_ALIGNMENT_SIZE)
uint32_t board_app_mcan_msg_buf[MCAN_SOC_MAX_COUNT][MCAN_MSG_BUF_SIZE_IN_WORDS];
BUILD_ASSERT((MCAN_MSG_BUF_SIZE_IN_WORDS * sizeof(uint32_t)) %
             MCAN_MSG_BUF_ALIGNMENT_SIZE == 0, "MCAN RAM slice must be aligned");
#endif

/* Default baudrate: 1Mbps @80MHz CAN clock */
#define DEFAULT_HPM_MCAN_CONFIG {         \
    .use_lowlevel_timing_setting = false, \
    .can_timing = {2, 29, 10, 2},       \
    .mode = mcan_mode_normal,  \
}

struct hpm_mcan_config {
    /* zephyr can config*/
    const struct can_driver_config common;
    /* hpmicro config*/
    MCAN_Type *base;
    clock_name_t clock_name;
    clk_src_t clock_src;
    uint32_t clock_div;
    void (*irq_config_func)(const struct device *dev);
    const struct pinctrl_dev_config *pincfg;
};

struct hpm_mcan_data {
    struct can_driver_data common;
    /* MCAN configuration */
    mcan_config_t config;
    uint32_t ext_filter_count;
    uint16_t ext_filters_index[HPM_CAN_EXT_FILTER_NUM_MAX];
    mcan_filter_elem_t ext_filters[HPM_CAN_EXT_FILTER_NUM_MAX];
    uint32_t std_filter_count;
    uint16_t std_filters_index[HPM_CAN_STD_FILTER_NUM_MAX];
    mcan_filter_elem_t std_filters[HPM_CAN_STD_FILTER_NUM_MAX];

    uint32_t filter_rtr;
    uint32_t filter_rtr_mask;

    /* RTOS misc. */
    struct k_mutex inst_mutex;
    struct k_mutex tx_mutex;
    enum can_state state;
    struct k_sem tx_sem;
    /* Protected by irq_lock; synchronous waiters retain their reserved slot. */
    uint32_t tx_reserved;
    uint32_t tx_pending;
    struct k_sem tx_fin_sem[HPM_MCAN_NUM_TX_BUF_ELEMENTS];

    /* TX callback */
    can_tx_callback_t tx_fin_cb[HPM_MCAN_NUM_TX_BUF_ELEMENTS];
    void *tx_fin_cb_arg[HPM_MCAN_NUM_TX_BUF_ELEMENTS];

    /* RX callback */
    can_rx_callback_t rx_cb_ext[HPM_CAN_EXT_FILTER_NUM_MAX];
    void *rx_cb_arg_ext[HPM_CAN_EXT_FILTER_NUM_MAX];

    can_rx_callback_t rx_cb_std[HPM_CAN_STD_FILTER_NUM_MAX];
    void *rx_cb_arg_std[HPM_CAN_STD_FILTER_NUM_MAX];

    /* State change callback */
    can_state_change_callback_t state_change_cb;
    void *state_change_cb_data;
    bool started;
};

#define DT_DRV_COMPAT hpmicro_hpm_mcan
LOG_MODULE_REGISTER(hpmicro_hpm_mcan, CONFIG_CAN_LOG_LEVEL);

static int hpm_mcan_get_state(const struct device *dev,
                             enum can_state *state,
                             struct can_bus_err_cnt *err_cnt);
static void hpm_mcan_tc_event_handler(const struct device *dev, uint32_t index);
static void hpm_mcan_state_change_handler(const struct device *dev);

/*
 * CAST CAN doesn't support reporting CAN filter index, this function mannually look up the filter index
 */
__attribute__((section(".isr")))
static uint32_t hpm_mcan_get_first_filter_index(const mcan_rx_message_t *buf,
                                        const struct hpm_mcan_data *data)
{
    uint32_t filter_index = -EINVAL;
    uint32_t ext_filter_count = data->ext_filter_count;
    uint32_t std_filter_count = data->std_filter_count;

    if (buf->use_ext_id) {
        for (uint32_t i = 0; i < ext_filter_count; i++) {
            const mcan_filter_elem_t *filter = &data->ext_filters[i];
            if ((buf->ext_id | filter->filter_mask) == (filter->filter_id | filter->filter_mask)) {
                filter_index = i;
                break;
            }
        }
    } else {
        for (uint32_t i = 0; i < std_filter_count; i++) {
            const mcan_filter_elem_t *filter = &data->std_filters[i];
            if ((buf->std_id | filter->filter_mask) == (filter->filter_id | filter->filter_mask)) {
                filter_index = i;
                break;
            }
        }
    }
    return filter_index;
}

/* Get MCAN message from RX BUF */
static void hpm_mcan_get_message_from_rxbuf(const struct device *dev, uint32_t buf_index)
{
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;
    can_rx_callback_t cb;
    struct can_frame frame;
    void *cb_arg;
    mcan_rx_message_t s_can_rx_buf;
    memset(&s_can_rx_buf, 0, sizeof(s_can_rx_buf));
    if (mcan_read_rxbuf(can, buf_index, &s_can_rx_buf) != status_success) {
        return;
    }

    uint32_t filter_index = hpm_mcan_get_first_filter_index(&s_can_rx_buf, data);
    memset(&frame, 0, sizeof(frame));
    if (s_can_rx_buf.use_ext_id) {
        frame.id = s_can_rx_buf.ext_id;
    } else {
        frame.id = s_can_rx_buf.std_id;
    }
    frame.flags = 0;
    if (s_can_rx_buf.canfd_frame) {
        frame.flags |= CAN_FRAME_FDF;
    }
    if (s_can_rx_buf.rtr) {
        frame.flags |= CAN_FRAME_RTR;
    }
    if (s_can_rx_buf.use_ext_id) {
        frame.flags |= CAN_FRAME_IDE;
    }
    if (s_can_rx_buf.bitrate_switch) {
        frame.flags |= CAN_FRAME_BRS;
    }
    frame.dlc = s_can_rx_buf.dlc;
    LOG_DBG("Frame on filter %d, ID: 0x%x", filter_index, frame.id);
    size_t data_len = can_dlc_to_bytes(frame.dlc);
    if (data_len > sizeof(frame.data)) {
        return;
    }
    for (uint32_t i = 0; i < data_len; i++) {
        frame.data[i] = s_can_rx_buf.data_8[i];
    }

    /* Handle RX filter callback */
    if (filter_index != -EINVAL) {
        /* If RTR bit does not match filter RTR mask and bit, drop current frame */
        bool rtr_filter_mask = (data->filter_rtr_mask & BIT(filter_index)) != 0;
        bool rtr_filter = (data->filter_rtr & BIT(filter_index)) != 0;
        bool rtr_in_frame = (frame.flags & CAN_FRAME_RTR);
        if ((rtr_filter_mask != rtr_in_frame) || (rtr_filter != rtr_in_frame)) {
            return;
        }

        if (s_can_rx_buf.use_ext_id) {
            cb = data->rx_cb_ext[filter_index];
            cb_arg = data->rx_cb_arg_ext[filter_index];
        } else {
            cb = data->rx_cb_std[filter_index];
            cb_arg = data->rx_cb_arg_std[filter_index];
        }

        if (cb != NULL) {
            cb(dev, &frame, cb_arg);
        } else {
            LOG_DBG("cb missing");
        }
    }
}

/* Fast ITCM RX FIFO reader for classic CAN (8-byte elements in AHB_SRAM). */
__attribute__((section(".isr")))
static bool hpm_mcan_read_rxfifo_fast(const struct device *dev, MCAN_Type *can, uint32_t fifo_index, mcan_rx_message_t *rx_frame)
{
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1) && !defined(CONFIG_CAN_FD_MODE)
    const uint32_t rxfs = (fifo_index == 0U) ? can->RXF0S : can->RXF1S;
    if (MCAN_RXF0S_F0FL_GET(rxfs) == 0U) {
        return false;
    }
    const uint32_t elem_index = MCAN_RXF0S_F0GI_GET(rxfs);
    const uint32_t offset = (fifo_index == 0U) ? (MCAN_RXF0C_F0SA_GET(can->RXF0C) << 2)
                                               : (MCAN_RXF1C_F1SA_GET(can->RXF1C) << 2);
    const uint32_t *msg_hdr = (const uint32_t *)(mcan_get_ram_base(can) + offset + (16U * elem_index));
    uint32_t *dst = (uint32_t *)rx_frame;
    dst[0] = msg_hdr[0];
    dst[1] = msg_hdr[1];
    rx_frame->data_32[0] = msg_hdr[2];
    rx_frame->data_32[1] = msg_hdr[3];
    if (fifo_index == 0U) {
        can->RXF0A = elem_index;
    } else {
        can->RXF1A = elem_index;
    }
    (void)dev;
    return true;
#else
    (void)dev;
    return mcan_read_rxfifo(can, fifo_index, rx_frame) == status_success;
#endif
}

/* Get MCAN message from RX FIFO */
__attribute__((section(".isr")))
static bool hpm_mcan_get_message_from_rxfifo(const struct device *dev, uint32_t fifo_index)
{
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;
    can_rx_callback_t cb;
    struct can_frame frame;
    void *cb_arg;
    mcan_rx_message_t s_can_rx_buf;
    if (!hpm_mcan_read_rxfifo_fast(dev, can, fifo_index, &s_can_rx_buf)) {
        return false;
    }

    uint32_t filter_index = hpm_mcan_get_first_filter_index(&s_can_rx_buf, data);
    if (filter_index == (uint32_t)-EINVAL) {
        return true;
    }

    uint8_t flags = 0U;
    if (s_can_rx_buf.use_ext_id) {
        frame.id = s_can_rx_buf.ext_id;
        flags |= CAN_FRAME_IDE;
    } else {
        frame.id = s_can_rx_buf.std_id;
    }
    if (s_can_rx_buf.canfd_frame) {
        flags |= CAN_FRAME_FDF;
    }
    if (s_can_rx_buf.rtr) {
        flags |= CAN_FRAME_RTR;
    }
    if (s_can_rx_buf.bitrate_switch) {
        flags |= CAN_FRAME_BRS;
    }
    frame.flags = flags;
    frame.dlc = s_can_rx_buf.dlc;
    size_t data_len = can_dlc_to_bytes(frame.dlc);
    if (data_len > sizeof(frame.data)) {
        return true;
    }
    memcpy(frame.data, s_can_rx_buf.data_8, data_len);

    /* If RTR bit does not match filter RTR mask and bit, drop current frame */
    bool rtr_filter_mask = (data->filter_rtr_mask & BIT(filter_index)) != 0;
    bool rtr_filter = (data->filter_rtr & BIT(filter_index)) != 0;
    bool rtr_in_frame = (flags & CAN_FRAME_RTR) != 0;
    if ((rtr_filter_mask != rtr_in_frame) || (rtr_filter != rtr_in_frame)) {
        return true;
    }

    if (s_can_rx_buf.use_ext_id) {
        cb = data->rx_cb_ext[filter_index];
        cb_arg = data->rx_cb_arg_ext[filter_index];
    } else {
        cb = data->rx_cb_std[filter_index];
        cb_arg = data->rx_cb_arg_std[filter_index];
    }

    if (cb != NULL) {
        cb(dev, &frame, cb_arg);
    }
    return true;
}

__attribute__((section(".isr")))static void hpm_mcan_isr(const struct device *dev)
{
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    uint32_t flags = mcan_get_interrupt_flags(can);
    /* Acknowledge NEW_MSG before draining. Clearing it after a callback can
     * erase a notification for another frame that arrived during the callback.
     * Service actual fill levels even if NEW_MSG was lost in an earlier ISR. */
    const uint32_t rx_new_flags = MCAN_INT_RXFIFO0_NEW_MSG | MCAN_INT_RXFIFO1_NEW_MSG;
    mcan_clear_interrupt_flags(can, flags & rx_new_flags);
    flags &= ~rx_new_flags;
    while (MCAN_RXF0S_F0FL_GET(can->RXF0S) != 0U) {
        if (!hpm_mcan_get_message_from_rxfifo(dev, 0)) {
            break;
        }
    }
    while (MCAN_RXF1S_F1FL_GET(can->RXF1S) != 0U) {
        if (!hpm_mcan_get_message_from_rxfifo(dev, 1)) {
            break;
        }
    }
    /* New message is available in RXBUF */
    if ((flags & MCAN_INT_MSG_STORE_TO_RXBUF) != 0U) {
        /* NOTE: Below code is for demonstration purpose, the performance is not optimized
         *       Users should optimize the performance according to real use case.
         */
        for (uint32_t buf_index = 0; buf_index < MCAN_RXBUF_SIZE_CAN_DEFAULT; buf_index++) {
            if (mcan_is_rxbuf_data_available(can, buf_index)) {
                hpm_mcan_get_message_from_rxbuf(dev, buf_index);
                mcan_clear_rxbuf_data_available_flag(can, buf_index);
            }
        }
    }
    /* Transmit completed */
    if ((flags & MCAN_EVENT_TRANSMIT) != 0U) {
        /* Acknowledge before releasing the slot: a newly submitted frame must
         * not have its completion cleared by the tail of this ISR. */
        mcan_clear_interrupt_flags(can, flags & MCAN_EVENT_TRANSMIT);
        flags &= ~MCAN_EVENT_TRANSMIT;
        struct hpm_mcan_data *data = dev->data;
        /* TXBTO retains old completions until a new request for that slot.
         * Only software-pending slots with no hardware request may complete. */
        const uint32_t completed = can->TXBTO & ~can->TXBRP & data->tx_pending;
        for (uint32_t index = 0; index < HPM_MCAN_NUM_TX_BUF_ELEMENTS; ++index) {
            if ((completed & BIT(index)) != 0U) {
                hpm_mcan_tc_event_handler(dev, index);
            }
        }
    }

    /* Error happened */
    if ((flags & MCAN_EVENT_ERROR) != 0) {
        hpm_mcan_state_change_handler(dev);
    }

    mcan_clear_interrupt_flags(can, flags);
}

static int hpm_mcan_init(const struct device *dev)
{
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    MCAN_Type *can = cfg->base;
    hpm_stat_t status;

    k_mutex_init(&data->inst_mutex);
    k_mutex_init(&data->tx_mutex);
    k_sem_init(&data->tx_sem, HPM_MCAN_NUM_TX_BUF_ELEMENTS, HPM_MCAN_NUM_TX_BUF_ELEMENTS);
    data->tx_reserved = 0U;
    data->tx_pending = 0U;

    for (uint32_t i= 0; i < ARRAY_SIZE(data->tx_fin_sem); i++) {
        k_sem_init(&data->tx_fin_sem[i], 0, 1);
    }

    data->filter_rtr = 0;
    data->filter_rtr_mask = 0;

    /* Configure dt provided device signals when available */
    ret = pinctrl_apply_state(cfg->pincfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        LOG_ERR("CAN pinctrl setup failed (%d)", ret);
        return ret;
    }

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    const uint32_t instance = mcan_get_instance_from_base(can);
    if (instance >= ARRAY_SIZE(board_app_mcan_msg_buf)) {
        return -EINVAL;
    }
    const mcan_msg_buf_attr_t msg_buf_attr = {
        .ram_base = (uint32_t)&board_app_mcan_msg_buf[instance][0],
        .ram_size = sizeof(board_app_mcan_msg_buf[instance]),
    };
    status = mcan_set_msg_buf_attr(can, &msg_buf_attr);
    if (status != status_success) {
        LOG_ERR("MCAN set msg buf in AHB RAM failed");
        return -EAGAIN;
    }
#endif

    mcan_get_default_config(can, config);

    config->baudrate = cfg->common.bitrate;

    clock_add_to_group(cfg->clock_name, 0);

    clock_set_source_divider(cfg->clock_name, cfg->clock_src, cfg->clock_div);

    /* Set Interrupt Enable Mask: enable TXBTIE per-slot only for Zephyr can_send() */
    uint32_t interrupt_mask = MCAN_EVENT_RECEIVE | MCAN_EVENT_TRANSMIT | MCAN_EVENT_ERROR;
    config->interrupt_mask = interrupt_mask;
    config->txbuf_trans_interrupt_mask = 0UL;

    /* Set CAN filter list */
    config->all_filters_config.ext_id_filter_list.mcan_filter_elem_count = data->ext_filter_count;
    config->all_filters_config.ext_id_filter_list.filter_elem_list = data->ext_filters;
    config->all_filters_config.std_id_filter_list.mcan_filter_elem_count = data->std_filter_count;
    config->all_filters_config.std_id_filter_list.filter_elem_list = data->std_filters;

    mcan_get_default_ram_config(can, &config->ram_config, IS_ENABLED(CONFIG_CAN_FD_MODE));
    if (config->ram_config.txbuf_dedicated_txbuf_elem_count < HPM_MCAN_NUM_TX_BUF_ELEMENTS) {
        LOG_ERR("Insufficient dedicated MCAN TX buffers");
        return -EINVAL;
    }

    uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
    status = mcan_init(can, config, can_clk_freq);
    /* printk("CAN: clock=%lu baud=%lu NBTP=0x%08lx\n",
           (unsigned long)can_clk_freq, (unsigned long)config->baudrate,
           (unsigned long)can->NBTP); */
    if (status != status_success) {
        ret = -EAGAIN;
    } else {
        cfg->irq_config_func(dev);
    }

    return ret;
}


static int hpm_mcan_set_mode(const struct device *dev, can_mode_t mode)
{
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    MCAN_Type *mcan = cfg->base;
    struct can_driver_data *common = &data->common;

    if (data->started) {
		return -EBUSY;
	}

#if !defined(CONFIG_CAN_FD_MODE)
    if ((mode & CAN_MODE_FD) != 0) {
        LOG_ERR("unsupported mode: 0x%08x", mode);
        return -ENOTSUP;
    }
#endif /* CONFIG_CAN_FD_MODE */

    if ((mode & CAN_MODE_LOOPBACK) != 0) {
        config->mode = mcan_mode_loopback_internal;
        mcan->CCCR |= MCAN_CCCR_MON_MASK | MCAN_CCCR_TEST_MASK;
        mcan->TEST |= MCAN_TEST_LBCK_MASK;
    }
    else if ((mode & CAN_MODE_LISTENONLY) != 0) {
        config->mode = mcan_mode_listen_only;
        mcan->CCCR |= MCAN_CCCR_MON_MASK;
    } else {
        config->mode = mcan_mode_normal;
        mcan->CCCR &= ~(MCAN_CCCR_MON_MASK | MCAN_CCCR_TEST_MASK);
    }

#ifdef CONFIG_CAN_FD_MODE
    if ((mode & CAN_MODE_FD)!=0) {
        config->enable_canfd = 1;
    }
#endif /* CONFIG_CAN_FD_MODE */

    common->mode = mode;

    return 0;
}


/**
 * @brief Set bit timing for MCAN 2.0B/ MCAN-FD norminal
 */
static int hpm_mcan_set_timing(const struct device *dev, const struct can_timing *timing)
{
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *mcan = cfg->base;
    uint32_t bitrate =0;

    if (data->started) {
		return -EBUSY;
	}

    mcan_config_t *config = &data->config;

    uint32_t mcan_clk_freq = clock_get_frequency(cfg->clock_name);

    bitrate = mcan_clk_freq / (timing->prescaler * (1 + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2));

    config ->baudrate = bitrate;

    hpm_stat_t status = mcan_init(mcan, config, mcan_clk_freq);
    if (status != status_success) {
        ret = -EAGAIN;
    }

    return ret;
}


static void convert_can_frame_to_mcan_frame(const struct can_frame *frame,
                                     mcan_tx_frame_t *tx_buf)
{
    if (frame->flags & CAN_FRAME_IDE) {
        tx_buf->ext_id = frame->id;
        tx_buf->use_ext_id =1;
    } else {
        tx_buf->std_id = frame->id;
    }
    tx_buf->dlc = frame->dlc;
    tx_buf->bitrate_switch = (uint16_t)((frame->flags & CAN_FRAME_BRS) != 0);
    tx_buf->rtr = (uint16_t)((frame->flags & CAN_FRAME_RTR) != 0);
    tx_buf->canfd_frame = (uint16_t)((frame->flags & CAN_FRAME_FDF) != 0);

    size_t msg_len = can_dlc_to_bytes(tx_buf->dlc);

    for (size_t i = 0; i < msg_len; i++) {
        tx_buf->data_8[i] = frame->data[i];
    }
}


static int hpm_mcan_send(const struct device *dev,
                        const struct can_frame *frame,
                        k_timeout_t timeout,
                        can_tx_callback_t callback,
                        void *user_data)
{
    int ret;
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;
    enum can_state state;
    hpm_stat_t status;

#ifdef CONFIG_CAN_FD_MODE
	if (((data->config.enable_canfd) != 0)) {
        if ((frame->flags & CAN_FRAME_ESI) != 0) {
            if ((frame->flags & CAN_FRAME_BRS) == 0) {
                LOG_ERR("unsupported CAN frame flags, CAN_FRAME_ESI Only valid in combination with CAN_FRAME_FDF");
                return -ENOTSUP;
            }
        }
        if ((frame->flags & (CAN_FRAME_RTR)) != 0) {
            LOG_ERR("unsupported CAN-FD frame flags 0x%02x", frame->flags);
            return -ENOTSUP;
        }
        if (frame->dlc > CANFD_MAX_DLC) {
            LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
            return -EINVAL;
        }
	} else {
        if ((frame->flags & (CAN_FRAME_FDF | CAN_FRAME_BRS | CAN_FRAME_ESI)) != 0) {
            LOG_ERR("unsupported CAN frame flags 0x%02x", frame->flags);
            return -ENOTSUP;
        }
        if (frame->dlc > CAN_MAX_DLC) {
            LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
            return -EINVAL;
        }
    }
#else
	if ((frame->flags & (CAN_FRAME_FDF | CAN_FRAME_BRS | CAN_FRAME_ESI)) != 0) {
		LOG_ERR("unsupported CAN frame flags 0x%02x", frame->flags);
		return -ENOTSUP;
	}

    if (frame->dlc > CAN_MAX_DLC) {
        LOG_ERR("DLC of %d exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
        return -EINVAL;
    }
#endif

    if (!data->started) {
		return -ENETDOWN;
	}

    (void) hpm_mcan_get_state(dev, &state, NULL);
    if (state == CAN_STATE_BUS_OFF) {
        LOG_DBG("Transmit failed, bus-off");
        return -ENETUNREACH;
    }

    ret = k_sem_take(&data->tx_sem, timeout);
    if (ret != 0) {
        return -EAGAIN;
    }

    mcan_tx_frame_t tx_buf;
    memset(&tx_buf, 0, sizeof(tx_buf));
    convert_can_frame_to_mcan_frame(frame, &tx_buf);

    ret = k_mutex_lock(&data->tx_mutex, timeout);
    if (ret != 0) {
        k_sem_give(&data->tx_sem);
        return -EAGAIN;
    }

    unsigned int key = irq_lock();
    uint32_t index;
    for (index = 0; index < HPM_MCAN_NUM_TX_BUF_ELEMENTS; ++index) {
        if ((data->tx_reserved & BIT(index)) == 0U) {
            break;
        }
    }
    if (index == HPM_MCAN_NUM_TX_BUF_ELEMENTS) {
        irq_unlock(key);
        k_mutex_unlock(&data->tx_mutex);
        k_sem_give(&data->tx_sem);
        return -EAGAIN;
    }

    data->tx_reserved |= BIT(index);
    data->tx_pending |= BIT(index);
    data->tx_fin_cb[index] = callback;
    data->tx_fin_cb_arg[index] = user_data;
    can->TXBTIE |= BIT(index);

    /* Publish metadata and submit atomically with respect to the completion ISR. */
    status = mcan_transmit_via_txbuf_nonblocking(can, index, &tx_buf);
    if (status != status_success) {
        can->TXBTIE &= ~BIT(index);
        data->tx_pending &= ~BIT(index);
        data->tx_reserved &= ~BIT(index);
    }
    irq_unlock(key);
    k_mutex_unlock(&data->tx_mutex);
    if (status != status_success) {
        k_sem_give(&data->tx_sem);
        return -EIO;
    }

    if (callback == NULL) {
        LOG_DBG("Waiting for TX complete");
        k_sem_take(&data->tx_fin_sem[index], K_FOREVER);
        key = irq_lock();
        data->tx_reserved &= ~BIT(index);
        irq_unlock(key);
        k_sem_give(&data->tx_sem);
    }

    return 0;
}

static int hpm_mcan_add_rx_filter_ext(const struct device *dev,
                            can_rx_callback_t callback,
                            void *user_data,
                            const struct can_filter *filter)
{
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;
    uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
    int filter_id = -ENOSPC;

    if (callback == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&data->inst_mutex, K_FOREVER);
    if (data->ext_filter_count < HPM_CAN_EXT_FILTER_NUM_MAX) {
        filter_id = data->ext_filter_count;
        data->ext_filter_count++;
    } else {
        return -ENOSPC;
    }

    mcan_config_t *can_config = &data->config;
    mcan_filter_elem_t *filter_ext = &data->ext_filters[filter_id];
    data->ext_filters_index[filter_id] = filter_id;
    filter_ext->filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
    filter_ext->filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
    filter_ext->can_id_type = MCAN_CAN_ID_TYPE_EXTENDED;
    filter_ext->filter_id = filter->id;
    filter_ext->filter_mask = ~filter->mask;

    can_config->all_filters_config.ext_id_filter_list.mcan_filter_elem_count = data->ext_filter_count;
    can_config->all_filters_config.ext_id_filter_list.filter_elem_list = data->ext_filters;

    if ((filter->flags & CAN_FRAME_RTR) != 0) {
		data->filter_rtr |= (1U << filter_id);
	} else {
		data->filter_rtr &= ~(1U << filter_id);
	}

	if ((filter->flags & CAN_FRAME_RTR) != 0) {
		data->filter_rtr_mask |= (1U << filter_id);
	} else {
		data->filter_rtr_mask &= ~(1U << filter_id);
	}

    (void) mcan_init(can, can_config, can_clk_freq);

    data->rx_cb_ext[filter_id] = callback;
    data->rx_cb_arg_ext[filter_id] = user_data;

    k_mutex_unlock(&data->inst_mutex);

    return filter_id;
}

static int hpm_mcan_add_rx_filter_std(const struct device *dev,
                            can_rx_callback_t callback,
                            void *user_data,
                            const struct can_filter *filter)
{
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;
    uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
    int filter_id = -ENOSPC;

    if (callback == NULL) {
        return -EINVAL;
    }

    k_mutex_lock(&data->inst_mutex, K_FOREVER);
    if (data->std_filter_count < HPM_CAN_STD_FILTER_NUM_MAX) {
        filter_id = data->std_filter_count;
        data->std_filter_count++;
    } else {
        return -ENOSPC;
    }

    mcan_config_t *can_config = &data->config;
    mcan_filter_elem_t *filter_std = &data->std_filters[filter_id];
    data->std_filters_index[filter_id] = filter_id;
    filter_std->filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
    filter_std->filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
    filter_std->can_id_type = MCAN_CAN_ID_TYPE_STANDARD;
    filter_std->filter_id = filter->id;
    filter_std->filter_mask = ~filter->mask;

    can_config->all_filters_config.std_id_filter_list.mcan_filter_elem_count = data->std_filter_count;
    can_config->all_filters_config.std_id_filter_list.filter_elem_list = data->std_filters;

    if ((filter->flags & CAN_FRAME_RTR) != 0) {
		data->filter_rtr |= (1U << filter_id);
	} else {
		data->filter_rtr &= ~(1U << filter_id);
	}

	if ((filter->flags & CAN_FRAME_RTR) != 0) {
		data->filter_rtr_mask |= (1U << filter_id);
	} else {
		data->filter_rtr_mask &= ~(1U << filter_id);
	}

    (void) mcan_init(can, can_config, can_clk_freq);

    data->rx_cb_std[filter_id] = callback;
    data->rx_cb_arg_std[filter_id] = user_data;

    k_mutex_unlock(&data->inst_mutex);

    return filter_id;
}

/*
 *  NOTE:
 *  MCAN_CTRL doesn't support change the MCAN filter at runtime
 *  Software need to re-initialize the MCAN controller if the changes to filter needs to be made.
 */
static int hpm_mcan_add_rx_filter(const struct device *dev,
                            can_rx_callback_t callback,
                            void *user_data,
                            const struct can_filter *filter)
{
    int filter_id;

	if ((filter->flags & ~(CAN_FILTER_IDE)) != 0U) {
		LOG_ERR("unsupported CAN filter flags 0x%02x", filter->flags);
		return -ENOTSUP;
	}

	if ((filter->flags & CAN_FILTER_IDE) != 0U) {
		filter_id = hpm_mcan_add_rx_filter_ext(dev, callback, user_data, filter);
	} else {
		filter_id = hpm_mcan_add_rx_filter_std(dev, callback, user_data, filter);
	}

    return filter_id;
}


/*
 *  NOTE:
 *  MCAN_CTRL doesn't support change the MCAN filter at runtime
 *  Software need to re-initialize the MCAN controller if the changes to filter needs to be made.
 */
static void hpm_mcan_remove_rx_filter(const struct device *dev, int filter_id)
{
    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    MCAN_Type *can = cfg->base;

    mcan_config_t *config = &data->config;
    k_mutex_lock(&data->inst_mutex, K_FOREVER);

    if (data->ext_filter_count > 0) {
        uint16_t last_filter_index = data->ext_filters_index[data->ext_filter_count -1];
        mcan_filter_elem_t *last_filter_elem = &data->ext_filters[data->ext_filter_count -1];
        for (uint32_t i = 0; i < data->ext_filter_count; i++) {
            if (data->ext_filters_index[i] == filter_id) {
                if (i != data->ext_filter_count - 1U) {
                    mcan_filter_elem_t *current_filter_elem = &data->ext_filters[i];
                    data->ext_filters_index[i] = last_filter_index;
                    current_filter_elem->filter_id = last_filter_elem->filter_id;
                    current_filter_elem->filter_mask = last_filter_elem->filter_mask;
                    current_filter_elem->filter_type = last_filter_elem->filter_type;
                    current_filter_elem->filter_config = last_filter_elem->filter_config;
                    current_filter_elem->can_id_type = last_filter_elem->can_id_type;
                }
                data->ext_filter_count -=1;
                uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
                config->all_filters_config.ext_id_filter_list.filter_elem_list = data->ext_filters;
                config->all_filters_config.ext_id_filter_list.mcan_filter_elem_count = data->ext_filter_count;
                (void) mcan_init(can, config, can_clk_freq);
                break;
            }
        }
    }

    if (data->std_filter_count > 0) {
        uint16_t last_filter_index = data->std_filters_index[data->std_filter_count -1];
        mcan_filter_elem_t *last_filter_elem = &data->std_filters[data->std_filter_count -1];
        for (uint32_t i = 0; i < data->std_filter_count; i++) {
            if (data->std_filters_index[i] == filter_id) {
                if (i != data->std_filter_count - 1U) {
                    mcan_filter_elem_t *current_filter_elem = &data->std_filters[i];
                    data->std_filters_index[i] = last_filter_index;
                    current_filter_elem->filter_id = last_filter_elem->filter_id;
                    current_filter_elem->filter_mask = last_filter_elem->filter_mask;
                    current_filter_elem->filter_type = last_filter_elem->filter_type;
                    current_filter_elem->filter_config = last_filter_elem->filter_config;
                    current_filter_elem->can_id_type = last_filter_elem->can_id_type;
                }
                data->std_filter_count -=1;
                uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
                config->all_filters_config.std_id_filter_list.filter_elem_list = data->std_filters;
                config->all_filters_config.std_id_filter_list.mcan_filter_elem_count = data->std_filter_count;
                (void) mcan_init(can, config, can_clk_freq);
                break;
            }
        }
    }

    k_mutex_unlock(&data->inst_mutex);
}


static int hpm_mcan_get_state(const struct device *dev,
                             enum can_state *state,
                             struct can_bus_err_cnt *err_cnt)
{
    int ret = 0;
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    const struct hpm_mcan_data *data = dev->data;

    if (!data->started) {
        if (state != NULL) {
            *state = CAN_STATE_STOPPED;
        }
        if (err_cnt != NULL) {
            err_cnt->tx_err_cnt = 0;
            err_cnt->rx_err_cnt = 0;
        }
        return 0;
    }

    if (state != NULL) {
        mcan_protocol_status_t protocol_status;
        mcan_parse_protocol_status(can->PSR, &protocol_status);
        if (protocol_status.in_bus_off_state) {
            *state = CAN_STATE_BUS_OFF;
        } else if (protocol_status.in_warning_state) {
            *state = CAN_STATE_ERROR_WARNING;
        } else if (protocol_status.in_error_passive_state) {
            *state = CAN_STATE_ERROR_PASSIVE;
        } else {
            *state = CAN_STATE_ERROR_ACTIVE;
        }
    }

    if (err_cnt != NULL) {
        mcan_error_count_t error_count;
        mcan_get_error_counter(can, &error_count);
        err_cnt->tx_err_cnt = error_count.transmit_error_count;
        err_cnt->rx_err_cnt = error_count.receive_error_count;
    }

    return ret;
}

#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
int hpm_mcan_recover(const struct device *dev, k_timeout_t timeout)
{
    struct hpm_mcan_data *data = dev->data;

    ARG_UNUSED(timeout);

    if (!data->started) {
        return -ENETDOWN;
    }

    return -ENOSYS;
}
#endif

/*  */
static void hpm_mcan_state_change_handler(const struct device *dev)
{
    struct hpm_mcan_data *data = dev->data;
    const can_state_change_callback_t cb = data->state_change_cb;
    void *cb_data = data->state_change_cb_data;
    struct can_bus_err_cnt err_cnt;
    enum can_state state;

    (void) hpm_mcan_get_state(dev, &state, &err_cnt);

    if (cb != NULL) {
        cb(dev, state, err_cnt, cb_data);
    }
}

static void hpm_mcan_set_state_change_callback(const struct device *dev,
                                                can_state_change_callback_t callback,
                                                void *user_data)
{
    struct hpm_mcan_data *data = dev->data;

    data->state_change_cb = callback;
    data->state_change_cb_data = user_data;
}

static void hpm_mcan_tc_event_handler(const struct device *dev, uint32_t index)
{
    const struct hpm_mcan_config *cfg = dev->config;
    MCAN_Type *can = cfg->base;
    struct hpm_mcan_data *data = dev->data;
    unsigned int key = irq_lock();
    can->TXBTIE &= ~BIT(index);
    if ((data->tx_pending & BIT(index)) == 0U) {
        irq_unlock(key);
        return;
    }
    data->tx_pending &= ~BIT(index);
    const can_tx_callback_t tx_cb = data->tx_fin_cb[index];
    void *const cb_arg = data->tx_fin_cb_arg[index];
    if (tx_cb != NULL) {
        data->tx_reserved &= ~BIT(index);
    }
    irq_unlock(key);
    if (tx_cb == NULL) {
        /* The synchronous caller releases the slot after consuming this signal. */
        k_sem_give(&data->tx_fin_sem[index]);
    } else {
        k_sem_give(&data->tx_sem);
        tx_cb(dev, 0, cb_arg);
    }
}


static int hpm_mcan_get_core_clock(const struct device *dev, uint32_t *rate)
{
    const struct hpm_mcan_config *cfg = dev->config;
    if (rate != NULL) {
        *rate = clock_get_frequency(cfg->clock_name);
    }
    return 0;
}


static int hpm_mcan_get_max_filters(const struct device *dev, bool ide)
{
    ARG_UNUSED(dev);
    if (ide) {
        return HPM_CAN_EXT_FILTER_NUM_MAX;
    } else {
        return HPM_CAN_STD_FILTER_NUM_MAX;
    }
}

#if CONFIG_CAN_FD_MODE
static int hpm_mcan_set_timing_data(const struct device *dev, const struct can_timing *timing)
{
    int ret = 0;

    const struct hpm_mcan_config *cfg = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *config = &data->config;
    MCAN_Type *can = cfg->base;
    uint32_t bitrate =0;

    if (data->started) {
		return -EBUSY;
	}

    uint32_t mcan_clk_freq = clock_get_frequency(cfg->clock_name);

    bitrate = mcan_clk_freq / (timing->prescaler * (1 + timing->prop_seg + timing->phase_seg1 + timing->phase_seg2));

    config ->baudrate_fd = bitrate;

    uint32_t can_clk_freq = clock_get_frequency(cfg->clock_name);
           dev->name, can_clk_freq, config->baudrate, (unsigned int)can->NBTP, (unsigned int)can->TDCR);
    hpm_stat_t status = mcan_init(can, config, can_clk_freq);

    if (status != status_success) {
        ret = -EAGAIN;
    }

    return ret;
}
#endif

static int hpm_mcan_start(const struct device *dev)
{
    const struct hpm_mcan_config *config = dev->config;
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *can_config = &data->config;
    MCAN_Type *can = config->base;

    if (data->started) {
        return -EALREADY;
    }

    uint32_t can_clk_freq = clock_get_frequency(config->clock_name);
    mcan_init(can, can_config, can_clk_freq);

    data->started = true;

    return 0;
}

static int hpm_mcan_stop(const struct device *dev)
{
    const struct hpm_mcan_config *config = dev->config;
    struct hpm_mcan_data *data = dev->data;

    if (!data->started) {
		return -EALREADY;
	}

    mcan_deinit(config->base);

    data->started = false;

    return 0;
}

static int hpm_mcan_get_capabilities(const struct device *dev, can_mode_t *cap)
{
    struct hpm_mcan_data *data = dev->data;
    mcan_config_t *can_config = &data->config;

    *cap = can_config->mode;

#if CONFIG_CAN_FD_MODE
	*cap |= CAN_MODE_FD;
#endif

    return 0;
}

static const struct can_driver_api hpm_mcan_driver_api = {
    .get_capabilities = hpm_mcan_get_capabilities,
    .set_mode = hpm_mcan_set_mode,
    .set_timing = hpm_mcan_set_timing,
    .send = hpm_mcan_send,
    .start = hpm_mcan_start,
    .stop = hpm_mcan_stop,
    .add_rx_filter = hpm_mcan_add_rx_filter,
    .remove_rx_filter = hpm_mcan_remove_rx_filter,
    .get_state = hpm_mcan_get_state,
    .set_state_change_callback = hpm_mcan_set_state_change_callback,
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
    .recover = hpm_mcan_recover,
#endif
    .get_core_clock = hpm_mcan_get_core_clock,
    .get_max_filters = hpm_mcan_get_max_filters,

    .timing_min = {
        .sjw = 2,
        .prop_seg = 2,
        .phase_seg1 = 3,
        .phase_seg2 = 2,
        .prescaler = 10,
    },
    .timing_max = {
        .sjw = 4,
        .prop_seg = 8,
        .phase_seg1 = 8,
        .phase_seg2 = 4,
        .prescaler = 512,
    },

#if CONFIG_CAN_FD_MODE
    .set_timing_data = hpm_mcan_set_timing_data,

    .timing_data_min = {
        .sjw = 2,
        .prop_seg = 0,
        .phase_seg1 = 7,
        .phase_seg2 = 2,
        .prescaler = 1,

    },
    .timing_data_max = {
        .sjw = 16,
        .prop_seg = 0,
        .phase_seg1 = 32,
        .phase_seg2 = 16,
        .prescaler = 32,
    }
#endif
};

#define HPM_MCAN_INIT(n)                     \
\
    PINCTRL_DT_INST_DEFINE(n); \
        static void hpm_mcan_irq_config_func##n(const struct device *dev); \
    \
    static const struct hpm_mcan_config hpm_mcan_cfg_##n = { \
        .common = CAN_DT_DRIVER_CONFIG_INST_GET(n, 0, 1000000), \
        .base = (MCAN_Type*)DT_INST_REG_ADDR(n), \
        .clock_name = (clock_name_t)DT_INST_PROP(n, clk_name), \
        .clock_src = (clk_src_t)DT_INST_PROP(n, clk_source), \
        .clock_div = DT_INST_PROP(n, clk_divider), \
        .irq_config_func = hpm_mcan_irq_config_func##n, \
        .pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n), \
    }; \
    \
    static struct hpm_mcan_data hpm_mcan_data_##n = {.config = DEFAULT_HPM_MCAN_CONFIG, }; \
    \
    CAN_DEVICE_DT_INST_DEFINE(n, hpm_mcan_init, \
                        NULL, &hpm_mcan_data_##n, \
                        &hpm_mcan_cfg_##n, \
                        POST_KERNEL, CONFIG_CAN_INIT_PRIORITY, \
                        &hpm_mcan_driver_api \
                        ); \
    static void hpm_mcan_irq_config_func##n(const struct device *dev) \
    {   \
        IRQ_CONNECT(DT_INST_IRQN(n), \
                DT_INST_IRQ(n, priority), hpm_mcan_isr,\
                DEVICE_DT_INST_GET(n), 0); \
                \
        irq_enable(DT_INST_IRQN(n)); \
    }

DT_INST_FOREACH_STATUS_OKAY(HPM_MCAN_INIT)
