#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gattc_api.h"
#include "esp_gatt_defs.h"
#include "driver/gpio.h"
#include "esp_system.h"

#define BOOT_BUTTON_GPIO  GPIO_NUM_0
#define BUILTIN_LED_GPIO   GPIO_NUM_2

#define TAG "INSIGNIA_HOST"
#define TARGET_DEVICE_NAME "Insignia BT5.0 Numeric KB"

// BLE HID Service & Characteristic UUIDs
#define ESP_GATT_UUID_HID_SVC              0x1812
#define ESP_GATT_UUID_HID_REPORT           0x2A4D
#define ESP_GATT_UUID_HID_PROTO_MODE       0x2A4E
#define ESP_GATT_UUID_HID_INFORMATION      0x2A4A
#define ESP_GATT_UUID_HID_REPORT_MAP       0x2A4B

static esp_gatt_if_t g_gattc_if = ESP_GATT_IF_NONE;
static uint16_t g_conn_id = 0;
static esp_bd_addr_t target_bda;
static bool is_connected = false;
static uint8_t target_addr_type = BLE_ADDR_TYPE_RANDOM; // Tracks the remote keypads true address type
static uint16_t hid_start_handle = 0x0000;
static uint16_t hid_end_handle = 0x0000;
static bool paired_device_found = false;
static int handshake_reads_completed = 0;

// Basic HID Keyboard Scancode Map for Numeric Keypad
static const char* decode_keypad_code(uint8_t code) {
    switch(code) {
        case 0x54: return "/";
        case 0x55: return "*";
        case 0x56: return "-";
        case 0x57: return "+";
        case 0x58: return "ENTER";
        case 0x59: return "1";
        case 0x5A: return "2";
        case 0x5B: return "3";
        case 0x5C: return "4";
        case 0x5D: return "5";
        case 0x5E: return "6";
        case 0x5F: return "7";
        case 0x60: return "8";
        case 0x61: return "9";
        case 0x62: return "0";
        case 0x63: return ".";
        case 0x2B: return "TAB";
        case 0x2A: return "BACKSPACE";
        default:   return NULL;
    }
}

static void monitor_boot_button_task(void *pvParameters) {
    // Configure GPIO 0 as input with pull-up enabled
    gpio_config_t io_conf_btn = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_btn);

    // NEW: Configure GPIO 2 as an output for the built-in confirmation LED
    gpio_config_t io_conf_led = {
        .pin_bit_mask = (1ULL << BUILTIN_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_led);

    uint32_t press_duration_ms = 0;

    while (1) {
        if (gpio_get_level(BOOT_BUTTON_GPIO) == 0) {
            press_duration_ms += 50;
            if (press_duration_ms >= 2000) { 
                ESP_LOGW(TAG, "==================================================");
                ESP_LOGW(TAG, "BOOT BUTTON HELD FOR 2 SECONDS! CLEARING CACHES...");
                ESP_LOGW(TAG, "==================================================");

                // 1. Fetch total count of bonded devices and remove them
                int dev_num = esp_ble_get_bond_device_num();
                if (dev_num > 0) {
                    esp_ble_bond_dev_t *dev_list = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
                    if (dev_list) {
                        if (esp_ble_get_bond_device_list(&dev_num, dev_list) == ESP_OK) {
                            for (int i = 0; i < dev_num; i++) {
                                esp_ble_remove_bond_device(dev_list[i].bd_addr);
                            }
                        }
                        free(dev_list);
                    }
                }

                // 2. Erase core NVS partition storage
                nvs_flash_deinit();
                nvs_flash_erase();
                
                // NEW: Visual blink confirmation (Blinks 3 times rapidly)
                ESP_LOGW(TAG, "Blinking built-in LED on GPIO 2 to confirm wipe...");
                for (int i = 0; i < 6; i++) {
                    gpio_set_level(BUILTIN_LED_GPIO, (i % 2 == 0) ? 1 : 0);
                    vTaskDelay(pdMS_TO_TICKS(100)); // 100ms interval per toggle
                }
                
                // Ensure LED is left off before rebooting
                gpio_set_level(BUILTIN_LED_GPIO, 0);

                ESP_LOGE(TAG, "System reset initiated! Release button to start fresh pairing mode.");
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_restart();
            }
        } else {
            press_duration_ms = 0; 
        }
        vTaskDelay(pdMS_TO_TICKS(50)); 
    }
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
            esp_ble_gap_start_scanning(0); // Continuous background scan
            break;
            
        case ESP_GAP_BLE_SCAN_RESULT_EVT: {
            esp_ble_gap_cb_param_t *scan_result = (esp_ble_gap_cb_param_t *)param;
            if (scan_result->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
                
                // AUTO-RECONNECT: Query local secure storage database cache for pre-bonded MAC addresses
                int dev_num = esp_ble_get_bond_device_num();
                if (dev_num > 0) {
                    esp_ble_bond_dev_t *dev_list = (esp_ble_bond_dev_t *)malloc(sizeof(esp_ble_bond_dev_t) * dev_num);
                    if (dev_list) {
                        if (esp_ble_get_bond_device_list(&dev_num, dev_list) == ESP_OK) {
                            for (int i = 0; i < dev_num; i++) {
                                if (memcmp(scan_result->scan_rst.bda, dev_list[i].bd_addr, ESP_BD_ADDR_LEN) == 0) {
                                    ESP_LOGW(TAG, "Recognized bonded keypad via MAC address! Reconnecting instantly...");
                                    memcpy(target_bda, scan_result->scan_rst.bda, ESP_BD_ADDR_LEN);
                                    target_addr_type = scan_result->scan_rst.ble_addr_type;
                                    paired_device_found = true;
                                    esp_ble_gap_stop_scanning();
                                    free(dev_list);
                                    break;
                                }
                            }
                        }
                        if (!paired_device_found) free(dev_list);
                    }
                }

                // Fallback: If no existing NVS encryption bond exists, parse complete name strings
                if (!paired_device_found) {
                    uint8_t *adv_name = NULL;
                    uint8_t adv_name_len = 0;
                    adv_name = esp_ble_resolve_adv_data(scan_result->scan_rst.ble_adv,
                                                        ESP_BLE_AD_TYPE_NAME_CMPL, &adv_name_len);
                    if (adv_name != NULL) {
                        if (strncmp((char *)adv_name, TARGET_DEVICE_NAME, adv_name_len) == 0) {
                            ESP_LOGI(TAG, "Found target keypad via name: %s. Initiating initial pairing...", TARGET_DEVICE_NAME);
                            memcpy(target_bda, scan_result->scan_rst.bda, ESP_BD_ADDR_LEN);
                            target_addr_type = scan_result->scan_rst.ble_addr_type;
                            esp_ble_gap_stop_scanning();
                        }
                    }
                }
            }
            break;
        }

        case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
            if (param->scan_stop_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                // Check if we manually stopped the scan to connect to a found device
                if (paired_device_found || (g_gattc_if != ESP_GATT_IF_NONE && !is_connected && target_bda[0] != 0)) {
                    ESP_LOGI(TAG, "Scan stopped intentionally for connection setup. Opening GATT link...");
                    esp_ble_gattc_open(g_gattc_if, target_bda, target_addr_type, true);
                } 
                // Otherwise, the 10-second duty-cycle scan window timed out naturally
                else if (!is_connected) {
                    ESP_LOGI(TAG, "Duty-cycle scan timed out. Keypad is asleep. Resting radio for 10 seconds...");
                    vTaskDelay(pdMS_TO_TICKS(10000)); 
                    
                    ESP_LOGI(TAG, "Waking up radio to check for keypad wakeup signals...");
                    esp_ble_gap_start_scanning(10); // Run another brief 10-second check
                }
            } else {
                ESP_LOGE(TAG, "Failed to stop BLE scanning engine, status = %d", param->scan_stop_cmpl.status);
            }
            break;
        
        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            if (param->ble_security.auth_cmpl.success) {
                ESP_LOGI(TAG, "Bonding / Pair Success with Keypad! Instantly target-searching HID service...");
                
                // Define a strict UUID target filter struct
                esp_bt_uuid_t target_svc_uuid = {
                    .len = ESP_UUID_LEN_16,
                    .uuid.uuid16 = ESP_GATT_UUID_HID_SVC // 0x1812
                };
                
                // FIXED: Passing the address of target_svc_uuid instead of NULL forces an instant filtered search
                esp_ble_gattc_search_service(g_gattc_if, g_conn_id, &target_svc_uuid);
            } else {
                ESP_LOGE(TAG, "Pairing Fail, reason = 0x%x", param->ble_security.auth_cmpl.fail_reason);
                esp_ble_gap_start_scanning(0);
            }
            break;

        case ESP_GAP_BLE_NC_REQ_EVT:
            ESP_LOGW(TAG, "==================================================");
            ESP_LOGW(TAG, "SECURITY QUERY: Auto-confirming numeric value: %lu", param->ble_security.key_notif.passkey);
            ESP_LOGW(TAG, "==================================================");
            esp_ble_confirm_reply(param->ble_security.key_notif.bd_addr, true);
            break;

        case ESP_GAP_BLE_KEY_EVT:
            ESP_LOGI(TAG, "Security encryption key exchange successful. Type: %d", param->ble_security.ble_key.key_type);
            break;

        case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
            ESP_LOGI(TAG, "Connection interval parameter update synced successfully with keypad hardware.");
            break;
            
        default:
            break;
    }
}

static void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if, esp_ble_gattc_cb_param_t *param) {
    switch (event) {
        case ESP_GATTC_REG_EVT:
            g_gattc_if = gattc_if;
            
            esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND; 
            esp_ble_io_cap_t iocap = ESP_IO_CAP_OUT; 
            uint8_t key_size = 16;
            uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK | ESP_BLE_CSR_KEY_MASK;
            uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK | ESP_BLE_CSR_KEY_MASK;
            
            esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
            esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
            esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
            esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
            esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));
            
            esp_ble_gap_set_scan_params(&(esp_ble_scan_params_t){
                .scan_type = BLE_SCAN_TYPE_ACTIVE,
                .own_addr_type = BLE_ADDR_TYPE_RANDOM,
                .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL, 
                // FIXED: Using corrected structural member name and enum token name
                .scan_duplicate = BLE_SCAN_DUPLICATE_ENABLE, 
                .scan_interval = 0x0400, 
                .scan_window = 0x0040        
            });
            break;

       // ADD THIS CASE inside gattc_event_handler switch structure:
        case ESP_GATTC_ENC_CMPL_CB_EVT:
            ESP_LOGI(TAG, "GATT Encryption layer secure. Initiating HID service search...");
            // Safely start service discovery now that encryption is stable
            esp_ble_gattc_search_service(g_gattc_if, g_conn_id, NULL);
            break;

        case ESP_GATTC_CONNECT_EVT:
            g_conn_id = param->connect.conn_id;
            is_connected = true;
            memcpy(target_bda, param->connect.remote_bda, ESP_BD_ADDR_LEN);
            
            ESP_LOGI(TAG, "GATT Connected. Enforcing high-speed connection parameters for HID keyboard...");
            esp_ble_conn_update_params_t conn_params = {
                .latency = 0,               
                .max_int = 0x000C,          // Speed optimization: 15ms Max interval (Standard Keyboard Spec)
                .min_int = 0x0008,          // Speed optimization: 10ms Min interval (Fires packets faster)
                .timeout = 0x012C           // 3000ms (3 seconds) Supervision Timeout
            };
            memcpy(conn_params.bda, param->connect.remote_bda, ESP_BD_ADDR_LEN);
            esp_ble_gap_update_conn_params(&conn_params);

            ESP_LOGI(TAG, "Initiating permanent secure cryptographic bonding routine...");
            esp_ble_set_encryption(param->connect.remote_bda, ESP_BLE_SEC_ENCRYPT_MITM);
            break;

        case ESP_GATTC_DISCONNECT_EVT:
            is_connected = false;
            paired_device_found = false;
            handshake_reads_completed = 0; // NEW: Reset counter on disconnect
            ESP_LOGW(TAG, "Keypad link severed (Inactivity Sleep Mode active). Entering duty-cycle monitoring...");
            esp_ble_gap_start_scanning(10); 
            break;

        case ESP_GATTC_SEARCH_RES_EVT: {
            if (param->search_res.srvc_id.uuid.uuid.uuid16 == ESP_GATT_UUID_HID_SVC) {
                ESP_LOGI(TAG, "Found HID Service! Start handle: 0x%x, End handle: 0x%x", 
                         param->search_res.start_handle, param->search_res.end_handle);
                // CRITICAL FIX: Save the true handles exposed by your Insignia keypad
                hid_start_handle = param->search_res.start_handle;
                hid_end_handle = param->search_res.end_handle;
            }
            break;
        }

        case ESP_GATTC_SEARCH_CMPL_EVT:
            ESP_LOGI(TAG, "Service search complete. Discovering all HID characteristics...");
            if (hid_start_handle == 0 || hid_end_handle == 0) {
                ESP_LOGE(TAG, "HID Service handle range was not initialized properly.");
                break;
            }

            uint16_t char_count = 0;
            esp_gatt_status_t status = esp_ble_gattc_get_attr_count(g_gattc_if, g_conn_id, 
                                                                   ESP_GATT_DB_CHARACTERISTIC, 
                                                                   hid_start_handle, hid_end_handle, 
                                                                   0, &char_count);
            
            if (status != ESP_GATT_OK || char_count == 0) {
                ESP_LOGE(TAG, "No characteristics found or error reading attributes count.");
                break;
            }

            esp_gattc_char_elem_t *char_buffer = (esp_gattc_char_elem_t *)malloc(sizeof(esp_gattc_char_elem_t) * char_count);
            if (!char_buffer) break;

            status = esp_ble_gattc_get_all_char(g_gattc_if, g_conn_id, hid_start_handle, hid_end_handle, 
                                                char_buffer, &char_count, 0);
            
            if (status == ESP_GATT_OK) {
                // FIX 1: Subscribe to ALL notify-capable characteristics to capture alternative layout instances
                for (int i = 0; i < char_count; i++) {
                    if (char_buffer[i].uuid.uuid.uuid16 == ESP_GATT_UUID_HID_REPORT && 
                        (char_buffer[i].properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY)) {
                        
                        ESP_LOGI(TAG, "Registering for Notify on HID Report Handle: 0x%x", char_buffer[i].char_handle);
                        esp_ble_gattc_register_for_notify(g_gattc_if, target_bda, char_buffer[i].char_handle);
                    }
                }
            }
            free(char_buffer); 
            break;

        case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
            ESP_LOGI(TAG, "Registered handle 0x%x. Discovering its exact CCCD descriptor...", param->reg_for_notify.handle);
            uint16_t notify_en = 0x0001; 
            uint16_t desc_count = 0;
            
            esp_ble_gattc_get_attr_count(g_gattc_if, g_conn_id, ESP_GATT_DB_DESCRIPTOR,
                                         hid_start_handle, hid_end_handle, param->reg_for_notify.handle, &desc_count);

            if (desc_count == 0) {
                // Fallback: Write directly to the known adjacent index if descriptor count reports 0
                uint16_t dynamic_cccd = param->reg_for_notify.handle + 1;
                ESP_LOGW(TAG, "Writing activation directly to target CCCD handle: 0x%x", dynamic_cccd);
                esp_ble_gattc_write_char_descr(g_gattc_if, g_conn_id, dynamic_cccd, sizeof(notify_en), 
                                               (uint8_t *)&notify_en, ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
                break;
            }

            esp_gattc_descr_elem_t *desc_buffer = (esp_gattc_descr_elem_t *)malloc(sizeof(esp_gattc_descr_elem_t) * desc_count);
            if (!desc_buffer) break;

            if (esp_ble_gattc_get_all_descr(g_gattc_if, g_conn_id, param->reg_for_notify.handle, desc_buffer, &desc_count, 0) == ESP_GATT_OK) {
                for (int d = 0; d < desc_count; d++) {
                    if (desc_buffer[d].uuid.uuid.uuid16 == ESP_GATT_UUID_CHAR_CLIENT_CONFIG) {
                        ESP_LOGI(TAG, "CCCD Match at Handle: 0x%x. Sending activation token via NO_RSP format...", desc_buffer[d].handle);
                        // FIX 2: Swapped ESP_GATT_WRITE_TYPE_RSP to ESP_GATT_WRITE_TYPE_NO_RSP to comply with keyboard hardware limits
                        esp_ble_gattc_write_char_descr(g_gattc_if, g_conn_id, desc_buffer[d].handle, 
                                                       sizeof(notify_en), (uint8_t *)&notify_en, 
                                                       ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
                        break;
                    }
                }
            }
            free(desc_buffer);
            break;
        }

        case ESP_GATTC_WRITE_DESCR_EVT:
            if (param->write.status == ESP_GATT_OK) {
                ESP_LOGI(TAG, "Keypad CCCD subscription active! Resolving final hardware indicators...");
                
                // Read the GAP Service PPCP attribute (UUID 0x2A04) to satisfy OS-level hooks
                esp_bt_uuid_t gap_uuid = {.len = ESP_UUID_LEN_16, .uuid.uuid16 = 0x2A04};
                uint16_t ppcp_count = 0;
                esp_gattc_char_elem_t ppcp_result;
                
                esp_ble_gattc_get_char_by_uuid(g_gattc_if, g_conn_id, 0x0001, 0xffff, gap_uuid, &ppcp_result, &ppcp_count);
                if (ppcp_count > 0) {
                    ESP_LOGI(TAG, "Executing mandatory handshake read at Handle 0x%x...", ppcp_result.char_handle);
                    esp_ble_gattc_read_char(g_gattc_if, g_conn_id, ppcp_result.char_handle, ESP_GATT_AUTH_REQ_NONE);
                }

                uint16_t total_chars = 0;
                esp_ble_gattc_get_attr_count(g_gattc_if, g_conn_id, ESP_GATT_DB_CHARACTERISTIC, 
                                             hid_start_handle, hid_end_handle, 0, &total_chars);
                
                if (total_chars > 0) {
                    esp_gattc_char_elem_t *c_buf = (esp_gattc_char_elem_t *)malloc(sizeof(esp_gattc_char_elem_t) * total_chars);
                    if (c_buf && esp_ble_gattc_get_all_char(g_gattc_if, g_conn_id, hid_start_handle, hid_end_handle, c_buf, &total_chars, 0) == ESP_GATT_OK) {
                        
                        for (int i = 0; i < total_chars; i++) {
                            if (c_buf[i].uuid.uuid.uuid16 == ESP_GATT_UUID_HID_PROTO_MODE) {
                                uint8_t proto_mode_value = 0x01; 
                                esp_ble_gattc_write_char(g_gattc_if, g_conn_id, c_buf[i].char_handle, 
                                                         sizeof(proto_mode_value), &proto_mode_value, 
                                                         ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
                            }
                            if (c_buf[i].uuid.uuid.uuid16 == ESP_GATT_UUID_HID_REPORT_MAP) {
                                esp_ble_gattc_read_char(g_gattc_if, g_conn_id, c_buf[i].char_handle, ESP_GATT_AUTH_REQ_NONE);
                            }
                            if (c_buf[i].uuid.uuid.uuid16 == ESP_GATT_UUID_HID_REPORT && 
                                (c_buf[i].properties & ESP_GATT_CHAR_PROP_BIT_READ)) {
                                ESP_LOGI(TAG, "Reading auxiliary HID Report on Handle 0x%x to finalize LED lines...", c_buf[i].char_handle);
                                esp_ble_gattc_read_char(g_gattc_if, g_conn_id, c_buf[i].char_handle, ESP_GATT_AUTH_REQ_NONE);
                            }
                        }
                    }
                    if (c_buf) free(c_buf);
                }

                // CRITICAL FINAL HANDSHAKE: Formally read back your own CCCD descriptor verification token
                ESP_LOGI(TAG, "Verifying descriptor verification token at Handle 0x1f...");
                esp_ble_gattc_read_char_descr(g_gattc_if, g_conn_id, 0x001f, ESP_GATT_AUTH_REQ_NONE);

            } else {
                ESP_LOGE(TAG, "Failed to write CCCD descriptor, status = %d", param->write.status);
            }
            break;
            
        case ESP_GATTC_READ_CHAR_EVT:
            if (param->read.status == ESP_GATT_OK) {
                ESP_LOGI(TAG, "Handshake parameter read complete for Handle 0x%x. Device bond confirmed!", param->read.handle);
            }
            break;

        case ESP_GATTC_READ_DESCR_EVT:
            if (param->read.status == ESP_GATT_OK) {
                ESP_LOGI(TAG, "CCCD Verification Descriptor read complete for Handle 0x%x.", param->read.handle);
                
                // CRITICAL LAYOUT FIX: Target the primary descriptor verification token handle directly
                if (param->read.handle == 0x001f) {
                    ESP_LOGW(TAG, "==================================================");
                    ESP_LOGW(TAG, "Keypad successfully initialized and listening for presses!");
                    ESP_LOGW(TAG, "==================================================");
                }
            }
            break;

        case ESP_GATTC_NOTIFY_EVT: {
            ESP_LOGD(TAG, "Incoming data stream packet length: %d", param->notify.value_len);
            if (param->notify.value_len > 0) {
                uint8_t *report = param->notify.value;
                
                // Print the raw hex buffer array to ensure we capture any custom vendor offsets
                printf("RAW HID PACKET: ");
                for(int r = 0; r < param->notify.value_len; r++) {
                    printf("0x%02X ", report[r]);
                }
                printf("\n");

                // Check EVERY byte index (0 to length) to intercept alternative numeric keypad formatting
                for (int i = 0; i < param->notify.value_len; i++) {
                    if (report[i] != 0) {
                        const char* key = decode_keypad_code(report[i]);
                        if (key != NULL) {
                            ESP_LOGW("KEYPRESS", "Decoded Value: [ %s ] at Index %d", key, i);
                        }
                    }
                }
            }
            break;
        }
        default:
            break;
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Keep Classic BT memory allocation safe for Dual Mode execution
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    
    // Configured for Dual Mode initialization to avoid INVALID_ARG core resets
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM)); 
    
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gattc_register_callback(gattc_event_handler));
    ESP_ERROR_CHECK(esp_ble_gattc_app_register(0));

    xTaskCreate(monitor_boot_button_task, "monitor_boot_btn", 3072, NULL, 5, NULL);
}
