#pragma once
#include "ICANController.hpp"
#include "stm32h7xx_hal.h"
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace STMHALCANCONTROLLER {
typedef struct {
    bool isNew;
    uint8_t data[8];
    ICANCONTROLLER::CANFilterCallback callback;
} CANFilterData_t;

class STMHALCANController : public ICANCONTROLLER::ICANController {
  public:
    STMHALCANController(FDCAN_HandleTypeDef* fdcan, const std::vector<uint16_t>& filter_ids);
    void init();
    ICANCONTROLLER::err_t write(uint32_t can_id, uint8_t* tx_buffer, uint8_t tx_buffer_size,
                                bool is_extended = false) override;
    ICANCONTROLLER::err_t read(uint32_t id, uint8_t* rx_buffer, uint16_t timeout_ms) override;
    ICANCONTROLLER::err_t addCallback(uint32_t can_id, ICANCONTROLLER::CANFilterCallback callback) override;
    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs);

    ~STMHALCANController();

  private:
    FDCAN_HandleTypeDef* hfdcan;
    const std::vector<uint16_t>& filter_ids;
    std::unordered_map<uint32_t, CANFilterData_t> filter_data;
};

} // namespace STMHALCANCONTROLLER
