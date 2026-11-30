#pragma once
#include "ICANController.hpp"
#include <cstdint>
#include <vector>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>

namespace ZEPHYRCANCONTROLLER {

typedef struct {
    uint32_t id;
    struct k_sem sem;
    uint8_t data[8];
    ICANCONTROLLER::CANFilterCallback callback;
} CANFilterData_t;

class ZephyrCANController : public ICANCONTROLLER::ICANController {
  public:
    ZephyrCANController(const struct device* can_dev, const std::vector<uint16_t>& filter_ids);
    void init();
    ICANCONTROLLER::err_t write(uint32_t can_id, uint8_t* tx_buffer, uint8_t tx_buffer_size,
                                bool is_extended = false) override;
    ICANCONTROLLER::err_t read(uint32_t id, uint8_t* rx_buffer, uint16_t timeout_ms) override;
    ICANCONTROLLER::err_t addCallback(uint32_t can_id, ICANCONTROLLER::CANFilterCallback callback) override;

    ~ZephyrCANController();

  private:
    CANFilterData_t* find(uint32_t id);
    static void rxCallback(const struct device* dev, struct can_frame* frame, void* user_data);

    const struct device* can_dev;
    std::vector<uint16_t> filter_ids;
    std::vector<CANFilterData_t> filter_data; // sized once in init(), never reallocated afterwards
};

} // namespace ZEPHYRCANCONTROLLER
