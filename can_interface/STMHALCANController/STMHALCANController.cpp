#include "ICANController.hpp"
#include "main.h"
#include <STMHALCANController.hpp>
#include <cstring>

using namespace ICANCONTROLLER;
using namespace STMHALCANCONTROLLER;

STMHALCANController::STMHALCANController(FDCAN_HandleTypeDef* hfdcan, const std::vector<uint16_t>& filter_ids)
    : hfdcan(hfdcan), filter_ids(filter_ids)
{}

void STMHALCANController::init(){
    
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID2    = 0x7FF;

    for (uint8_t i = 0; i < filter_ids.size(); i++)
    {   
        filter_data[filter_ids[i]] = {
            .isNew = false,
            .data = {0},
            .callback = nullptr
        };

        filter.FilterIndex = i;
        filter.FilterID1   = filter_ids[i];
        
        if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
        {
            Error_Handler();
        }
    }
    HAL_FDCAN_ConfigGlobalFilter(
        hfdcan,
        FDCAN_REJECT,
        FDCAN_REJECT,
        FDCAN_REJECT_REMOTE,
        FDCAN_REJECT_REMOTE
    );

    HAL_FDCAN_Start(hfdcan);
    HAL_FDCAN_ActivateNotification(
        hfdcan,
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
        0
    );
}

err_t STMHALCANController::write(uint32_t can_id, uint8_t* tx_buffer, uint8_t tx_buffer_size, bool is_extended)
{ 
    FDCAN_TxHeaderTypeDef txHeader = {};

    txHeader.Identifier          = can_id;
    txHeader.IdType              = FDCAN_STANDARD_ID;
    txHeader.TxFrameType          = FDCAN_DATA_FRAME;
    txHeader.DataLength           = tx_buffer_size;
    txHeader.ErrorStateIndicator  = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch        = FDCAN_BRS_OFF;
    txHeader.FDFormat              = FDCAN_CLASSIC_CAN;
    txHeader.TxEventFifoControl   = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker        = 0;
    HAL_StatusTypeDef status;
    
    status = HAL_FDCAN_AddMessageToTxFifoQ(
        hfdcan,
        &txHeader,
        tx_buffer
    );

    if (status != HAL_OK) return ICANCONTROLLER::WRITE_ERROR;
    return OK; 
}

err_t STMHALCANController::read(uint32_t id, uint8_t* rx_buffer, uint16_t timeout_ms) { 
    
    uint32_t start = HAL_GetTick();
    
    auto it = filter_data.find(id);
    if (it == filter_data.end()) {
        return READ_ERROR;
    }

    while (HAL_GetTick() - start < timeout_ms)
    {
        if (it->second.isNew)
        {   
            it->second.isNew = false;
            memcpy(rx_buffer, it->second.data, 8);
            return OK;
        }
    }
    return READ_ERROR; 
}

err_t STMHALCANController::addCallback(uint32_t can_id, ICANCONTROLLER::CANFilterCallback callback){
    
    auto it = filter_data.find(can_id);
    if (it == filter_data.end()) {
        return ICANCONTROLLER::ERROR;
    }
    it->second.callback = callback;
    
    return OK;
}

void STMHALCANController::HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs){
    static FDCAN_RxHeaderTypeDef rxHeader;
    static uint8_t rxData[8];
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)
    {
        if (HAL_FDCAN_GetRxMessage(
                hfdcan,
                FDCAN_RX_FIFO0,
                &rxHeader,
                rxData) == HAL_OK)
        {
            auto it = filter_data.find(rxHeader.Identifier);
            if (it != filter_data.end())
            {   
                memcpy(it->second.data, rxData, rxHeader.DataLength);
                it->second.isNew= true;
                if(it->second.callback != nullptr) it->second.callback(rxData, rxHeader.DataLength);
            }
        }
    }
}


STMHALCANController::~STMHALCANController() {}
