#include "zephyr_can_controller.hpp"
#include "ICANController.hpp"
#include <cstring>

using namespace ICANCONTROLLER;
using namespace ZEPHYRCANCONTROLLER;

ZephyrCANController::ZephyrCANController(const struct device* can_dev, const std::vector<uint16_t>& filter_ids)
    : can_dev(can_dev), filter_ids(filter_ids)
{
}

void ZephyrCANController::init()
{
    if (!device_is_ready(can_dev)) {
        printk("CAN device not ready\n");
        return;
    }

    filter_data.resize(filter_ids.size());

    for (size_t i = 0; i < filter_ids.size(); i++) {
        CANFilterData_t& fd = filter_data[i];
        fd.id               = filter_ids[i];
        memset(fd.data, 0, sizeof(fd.data));
        fd.callback = nullptr;
        k_sem_init(&fd.sem, 0, 1);

        struct can_filter filter = {};
        filter.id                = filter_ids[i];
        filter.mask              = CAN_STD_ID_MASK;
        filter.flags             = 0;

        int ret = can_add_rx_filter(can_dev, rxCallback, this, &filter);
        if (ret < 0) { printk("CAN filter 0x%x failed: %d\n", (unsigned)filter_ids[i], fd.id); }
    }

    int r = can_start(can_dev);
    if (r != 0 && r != -EALREADY) { printk("can_start failed: %d\n", r); }
}

err_t ZephyrCANController::write(uint32_t can_id, uint8_t* tx_buffer, uint8_t tx_buffer_size, bool is_extended)
{
    if (tx_buffer_size > 8) return WRITE_ERROR;

    struct can_frame frame = {};
    frame.id               = can_id;
    frame.dlc              = tx_buffer_size;
    frame.flags            = is_extended ? CAN_FRAME_IDE : 0;
    memcpy(frame.data, tx_buffer, tx_buffer_size);

    // A callback may call write() from interrupt context, where waiting is not allowed.
    k_timeout_t timeout = k_is_in_isr() ? K_NO_WAIT : K_MSEC(100);

    if (can_send(can_dev, &frame, timeout, nullptr, nullptr) != 0) return WRITE_ERROR;
    return OK;
}

err_t ZephyrCANController::read(uint32_t id, uint8_t* rx_buffer, uint16_t timeout_ms)
{
    CANFilterData_t* fd = find(id);
    if (fd == nullptr) {
        printk("NOT FOUND ID: %d\n", id);
        return READ_ERROR;
    }

    if (k_sem_take(&fd->sem, K_MSEC(timeout_ms)) != 0) return TIMEOUT;

    unsigned int key = irq_lock();
    memcpy(rx_buffer, fd->data, 8);
    irq_unlock(key);
    return OK;
}

err_t ZephyrCANController::addCallback(uint32_t can_id, ICANCONTROLLER::CANFilterCallback callback)
{
    CANFilterData_t* fd = find(can_id);
    if (fd == nullptr) return ICANCONTROLLER::ERROR;

    fd->callback = callback;
    return OK;
}

CANFilterData_t* ZephyrCANController::find(uint32_t id)
{
    for (auto& fd : filter_data) {
        if (fd.id == id) return &fd;
    }
    return nullptr;
}

void ZephyrCANController::rxCallback(const struct device*, struct can_frame* frame, void* controller)
{
    if (frame->flags & CAN_FRAME_RTR) return;
    auto* instance      = static_cast<ZephyrCANController*>(controller);
    CANFilterData_t* fd = instance->find(frame->id);
    if (fd == nullptr) return;
    if (fd->callback) fd->callback(frame->data, frame->dlc);
    else {
        memcpy(fd->data, frame->data, frame->dlc);
        k_sem_give(&fd->sem);
    }
}

ZephyrCANController::~ZephyrCANController()
{
    for (auto& fd : filter_data) {
        if (fd.id >= 0) can_remove_rx_filter(can_dev, fd.id);
    }
}
