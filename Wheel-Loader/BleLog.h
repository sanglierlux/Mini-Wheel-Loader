// Live log over Bluetooth Low Energy, next to the game controller.
//
// Bluepad32 runs on the BTstack Bluetooth stack, and the usual ESP32 BLE libraries can't share
// the radio with it. So this uses the Nordic UART service that is already part of BTstack.
//
// Everything below runs in the Bluetooth task, except sendToBleLog() and startBleLog().
#pragma once

#include <Arduino.h>

extern "C" {
#include <ble/gatt-service/nordic_spp_service_server.h>
#include <btstack.h>
}

// Made from BTstack's nordic_spp_service.gatt with its compile_gatt.py tool
#include "BleLogGatt.h"

const int BLE_LOG_LINE = 160;
const unsigned int BLE_LOG_HISTORY = 8000;  // characters kept for someone who connects later
const int BLE_LOG_PACKETS_PER_TICK = 4;     // keeps the radio free for the controller
const uint32_t BLE_LOG_TICK_MS = 100;

static QueueHandle_t bleLogQueue = nullptr;
static String bleLogHistory;
static unsigned int bleLogSent = 0;  // how much of the history the phone or PC already has
static hci_con_handle_t bleLogConnection = HCI_CON_HANDLE_INVALID;
static btstack_timer_source_t bleLogTimer;
static btstack_context_callback_registration_t bleLogStartRequest;

// Flags and the Nordic UART service, so the apps recognise the loader
static uint8_t bleLogAdvertisement[] = {
  2, BLUETOOTH_DATA_TYPE_FLAGS, 0x06,
  17, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS,
  0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E
};
static String bleLogName;
static uint8_t bleLogScanResponse[31];

static void bleLogCollect() {
  char line[BLE_LOG_LINE];
  while (xQueueReceive(bleLogQueue, line, 0) == pdTRUE) {
    bleLogHistory += line;
    bleLogHistory += "\r\n";
  }
  if (bleLogHistory.length() > BLE_LOG_HISTORY) {
    // Drop the oldest whole lines
    unsigned int cut = bleLogHistory.indexOf('\n', bleLogHistory.length() - BLE_LOG_HISTORY) + 1;
    bleLogHistory.remove(0, cut);
    bleLogSent = bleLogSent > cut ? bleLogSent - cut : 0;
  }
}

static void bleLogSend() {
  if (bleLogConnection == HCI_CON_HANDLE_INVALID) return;
  uint16_t packetSize = min((int)att_server_get_mtu(bleLogConnection) - 3, 180);
  for (int i = 0; i < BLE_LOG_PACKETS_PER_TICK && bleLogSent < bleLogHistory.length(); i++) {
    uint16_t size = min((unsigned int)packetSize, bleLogHistory.length() - bleLogSent);
    const uint8_t *data = (const uint8_t *)bleLogHistory.c_str() + bleLogSent;
    if (nordic_spp_service_server_send(bleLogConnection, data, size) != ERROR_CODE_SUCCESS) return;  // busy, next time
    bleLogSent += size;
  }
}

static void bleLogTick(btstack_timer_source_t *timer) {
  bleLogCollect();
  bleLogSend();
  btstack_run_loop_set_timer(timer, BLE_LOG_TICK_MS);
  btstack_run_loop_add_timer(timer);
}

static void bleLogEvent(uint8_t type, uint16_t, uint8_t *packet, uint16_t) {
  if (type != HCI_EVENT_PACKET || hci_event_packet_get_type(packet) != HCI_EVENT_GATTSERVICE_META) return;
  switch (hci_event_gattservice_meta_get_subevent_code(packet)) {
    case GATTSERVICE_SUBEVENT_SPP_SERVICE_CONNECTED:
      bleLogConnection = gattservice_subevent_spp_service_connected_get_con_handle(packet);
      bleLogSent = 0;  // start with the history
      // Talk every 60 to 120 ms instead of every 7.5 ms or so, the controller needs the radio
      gap_request_connection_parameter_update(bleLogConnection, 48, 96, 0, 400);
      break;
    case GATTSERVICE_SUBEVENT_SPP_SERVICE_DISCONNECTED:
      bleLogConnection = HCI_CON_HANDLE_INVALID;
      break;
  }
}

// Phones also ask for the name after connecting
static uint16_t bleLogRead(hci_con_handle_t, uint16_t attribute, uint16_t offset, uint8_t *buffer, uint16_t size) {
  if (attribute != ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE) return 0;
  return att_read_callback_handle_blob((const uint8_t *)bleLogName.c_str(), bleLogName.length(), offset, buffer, size);
}

static void bleLogStartInBluetoothTask(void *) {
  bd_addr_t noAddress = { 0 };
  att_server_init(bleLogProfile, bleLogRead, nullptr);
  nordic_spp_service_server_init(&bleLogEvent);
  gap_advertisements_set_params(800, 800, 0, 0, noAddress, 7, 0);  // every 500 ms
  gap_advertisements_set_data(sizeof(bleLogAdvertisement), bleLogAdvertisement);
  gap_scan_response_set_data(2 + bleLogName.length(), bleLogScanResponse);
  gap_advertisements_enable(1);

  btstack_run_loop_set_timer_handler(&bleLogTimer, &bleLogTick);
  btstack_run_loop_set_timer(&bleLogTimer, BLE_LOG_TICK_MS);
  btstack_run_loop_add_timer(&bleLogTimer);
}

// Call after BP32.setup(). The name can have up to 29 characters.
void startBleLog(const String &name) {
  bleLogName = name;
  bleLogScanResponse[0] = name.length() + 1;
  bleLogScanResponse[1] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
  memcpy(&bleLogScanResponse[2], name.c_str(), name.length());
  bleLogStartRequest.callback = &bleLogStartInBluetoothTask;
  btstack_run_loop_execute_on_main_thread(&bleLogStartRequest);
}

// Never waits: when the queue is full, the line is dropped
void sendToBleLog(const char *line) {
  if (!bleLogQueue) return;
  char copy[BLE_LOG_LINE];
  strlcpy(copy, line, sizeof(copy));
  xQueueSend(bleLogQueue, copy, 0);
}
