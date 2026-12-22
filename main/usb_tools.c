#include "usb_tools.h"

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "board_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdcard.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"

static const char *TAG = "usb_tools";

#define USB_LOG_CSV SD_MOUNT_POINT "/usb_log.csv"

static SemaphoreHandle_t       s_lock;
static usb_host_client_handle_t s_client;
static usb_device_handle_t      s_open_dev;
static usb_status_t             s_st;
static volatile bool            s_cycle_req;

static bool lock(void)   { return s_lock && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE; }
static void unlock(void) { if (s_lock) xSemaphoreGive(s_lock); }

static void str_desc_to_ascii(const usb_str_desc_t *desc, char *out, size_t sz)
{
    if (!out || sz == 0) return;
    out[0] = '\0';
    if (!desc || desc->bLength < 2) return;
    size_t chars = (desc->bLength - 2) / 2;
    size_t o = 0;
    for (size_t i = 0; i < chars && o + 1 < sz; i++) {
        uint16_t ch = desc->wData[i];
        if (ch >= 0x20 && ch <= 0x7E) {
            out[o++] = (ch == ',' || ch == '"' || ch == '\r' || ch == '\n') ? ' ' : (char)ch;
        }
    }
    out[o] = '\0';
}

static const char *speed_str(uint8_t sp)
{
    switch (sp) {
    case USB_SPEED_HIGH: return "HS480M";
    case USB_SPEED_FULL: return "FS12M";
    case USB_SPEED_LOW:  return "LS1.5M";
    default:             return "UNK";
    }
}

static void log_usb_csv(const usb_dev_info_t *d)
{
    if (!sdcard_mounted()) return;
    struct stat st;
    bool need_hdr = (stat(USB_LOG_CSV, &st) != 0 || st.st_size == 0);
    FILE *f = fopen(USB_LOG_CSV, "a");
    if (!f) return;
    if (need_hdr) {
        fprintf(f, "UptimeSec,VID,PID,Speed,PowerMA,Class,Mfr,Product,Serial\n");
    }
    uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    fprintf(f, "%lu,%04X,%04X,%s,%u,\"%s\",\"%s\",\"%s\",\"%s\"\n",
            (unsigned long)up_s,
            (unsigned)d->vid, (unsigned)d->pid,
            speed_str(d->speed),
            (unsigned)d->max_power_ma,
            d->cls_label, d->mfr, d->product, d->serial);
    fflush(f);
    fsync(fileno(f));
    fclose(f);
}

static void usb_client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    (void)arg;
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        if (s_open_dev) {
            usb_host_device_close(s_client, s_open_dev);
            s_open_dev = NULL;
        }
        usb_device_handle_t dev_hdl = NULL;
        if (usb_host_device_open(s_client, msg->new_dev.address, &dev_hdl) != ESP_OK || !dev_hdl) {
            ESP_LOGW(TAG, "USB open addr=%u failed", (unsigned)msg->new_dev.address);
            return;
        }
        s_open_dev = dev_hdl;

        usb_dev_info_t info = {0};
        info.connected = true;
        info.addr = msg->new_dev.address;

        usb_device_info_t hinfo;
        if (usb_host_device_info(dev_hdl, &hinfo) == ESP_OK) {
            info.speed = (uint8_t)hinfo.speed;
            str_desc_to_ascii(hinfo.str_desc_manufacturer, info.mfr, sizeof(info.mfr));
            str_desc_to_ascii(hinfo.str_desc_product, info.product, sizeof(info.product));
            str_desc_to_ascii(hinfo.str_desc_serial_num, info.serial, sizeof(info.serial));
        }

        const usb_device_desc_t *dd = NULL;
        if (usb_host_get_device_descriptor(dev_hdl, &dd) == ESP_OK && dd) {
            info.vid = dd->idVendor;
            info.pid = dd->idProduct;
            info.dev_class = dd->bDeviceClass;
            info.dev_subclass = dd->bDeviceSubClass;
            info.dev_proto = dd->bDeviceProtocol;
        }

        bool has_hub = (info.dev_class == 0x09);
        bool has_audio = false, has_video = false, has_wl = false, has_vendor = false;
        const usb_config_desc_t *cd = NULL;
        if (usb_host_get_active_config_descriptor(dev_hdl, &cd) == ESP_OK && cd) {
            info.max_power_ma = (uint16_t)cd->bMaxPower * 2U;
            info.num_ifaces = cd->bNumInterfaces;
            int off = 0;
            const usb_standard_desc_t *cur = (const usb_standard_desc_t *)cd;
            while ((cur = usb_parse_next_descriptor(cur, cd->wTotalLength, &off)) != NULL) {
                if (cur->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE && cur->bLength >= 9) {
                    const usb_intf_desc_t *intf = (const usb_intf_desc_t *)cur;
                    switch (intf->bInterfaceClass) {
                    case 0x01: has_audio = true; break;
                    case 0x02:
                    case 0x0A: info.has_cdc = true; break;
                    case 0x03: info.has_hid = true; break;
                    case 0x08: info.has_msc = true; break;
                    case 0x09: has_hub = true; break;
                    case 0x0E: has_video = true; break;
                    case 0xE0: has_wl = true; break;
                    case 0xFF: has_vendor = true; break;
                    default: break;
                    }
                }
            }
        }

        if (info.has_hid && info.has_msc) {
            info.badusb_warn = true;
            snprintf(info.cls_label, sizeof(info.cls_label), "HID+MSC WARN");
        } else if (info.has_hid) {
            info.badusb_warn = true;
            snprintf(info.cls_label, sizeof(info.cls_label), "HID KEY/MOUSE");
        } else if (info.has_msc) {
            snprintf(info.cls_label, sizeof(info.cls_label), "MASS STORAGE");
        } else if (info.has_cdc) {
            snprintf(info.cls_label, sizeof(info.cls_label), "CDC SERIAL");
        } else if (has_hub) {
            snprintf(info.cls_label, sizeof(info.cls_label), "USB HUB");
        } else if (has_video) {
            snprintf(info.cls_label, sizeof(info.cls_label), "UVC VIDEO");
        } else if (has_audio) {
            snprintf(info.cls_label, sizeof(info.cls_label), "UAC AUDIO");
        } else if (has_wl) {
            snprintf(info.cls_label, sizeof(info.cls_label), "WIRELESS CTRL");
        } else if (has_vendor) {
            snprintf(info.cls_label, sizeof(info.cls_label), "VENDOR SPEC");
        } else {
            snprintf(info.cls_label, sizeof(info.cls_label), "CLASS 0x%02X", (unsigned)info.dev_class);
        }

        log_usb_csv(&info);
        ESP_LOGI(TAG, "USB NEW %04X:%04X %s %umA [%s] %s / %s",
                 (unsigned)info.vid, (unsigned)info.pid,
                 speed_str(info.speed), (unsigned)info.max_power_ma,
                 info.cls_label, info.mfr, info.product);

        if (lock()) {
            s_st.plug_events++;
            s_st.dev = info;
            unlock();
        }
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        if (s_open_dev && msg->dev_gone.dev_hdl == s_open_dev) {
            usb_host_device_close(s_client, s_open_dev);
            s_open_dev = NULL;
        } else if (msg->dev_gone.dev_hdl) {
            usb_host_device_close(s_client, msg->dev_gone.dev_hdl);
        }
        ESP_LOGI(TAG, "USB device removed");
        if (lock()) {
            s_st.dev.connected = false;
            unlock();
        }
    }
}

static void usb_host_lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (s_cycle_req) {
            s_cycle_req = false;
            ESP_LOGI(TAG, "cycling USB root port power");
            usb_host_lib_set_root_port_power(false);
            vTaskDelay(pdMS_TO_TICKS(250));
            usb_host_lib_set_root_port_power(true);
        }
        uint32_t flags = 0;
        esp_err_t err = usb_host_lib_handle_events(pdMS_TO_TICKS(100), &flags);
        if (err == ESP_ERR_TIMEOUT) continue;
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

static void usb_client_task(void *arg)
{
    (void)arg;
    usb_host_client_config_t ccfg = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {
            .client_event_callback = usb_client_event_cb,
            .callback_arg = NULL,
        },
    };
    if (usb_host_client_register(&ccfg, &s_client) != ESP_OK) {
        ESP_LOGW(TAG, "usb_host_client_register failed");
        vTaskDelete(NULL);
        return;
    }
    for (;;) {
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(200));
    }
}

esp_err_t usb_tools_start(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    usb_host_config_t cfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
        .peripheral_map = 0, /* ESP32-P4 High-Speed USB 2.0 OTG */
    };
    esp_err_t err = usb_host_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    if (lock()) {
        s_st.host_ready = true;
        unlock();
    }

    xTaskCreatePinnedToCore(usb_host_lib_task, "usb_lib", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(usb_client_task, "usb_cli", 4096, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "USB 2.0 OTG Host ready (HS root port)");
    return ESP_OK;
}

void usb_tools_get_status(usb_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (lock()) {
        *out = s_st;
        unlock();
    }
}

void usb_tools_cycle_port(void)
{
    s_cycle_req = true;
}
