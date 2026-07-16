#include <Arduino.h>

#include "app/camera_runtime.h"
#include "app/runtime_config.h"
#include "config/camera_pins.h"
#include "transport/camera_server.h"
#include "vision/vision_i2c.h"

void setup()
{
    Serial.begin(115200);
    delay(300);
    Serial.println("[CAM] clean camera firmware v2 starting");
    Serial.printf("[CAM] PSRAM=%u bytes free=%u\n", ESP.getPsramSize(), ESP.getFreePsram());
    camera_config_begin();
    if (!vision_i2c_begin()) Serial.println("[CAM] I2C slave init failed");
    if (!camera_runtime_initialize()) {
        Serial.println("[CAM] camera/vision initialization failed");
        return;
    }
    if (!camera_server_begin(CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT)) {
        Serial.println("[CAM] HTTP/UDP server initialization failed");
        return;
    }
    if (!camera_runtime_start()) {
        Serial.println("[CAM] capture/vision task start failed");
        return;
    }
    Serial.println("[CAM] ready");
}

void loop()
{
    // HTTP/UDP handling runs in its own Core 0 task so camera work on Core 1
    // cannot starve subscriptions or parameter requests.
    delay(1000);
}
