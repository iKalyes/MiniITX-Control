#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include "wifi_setup.h"

bool shouldRestart = false;

void saveConfigCallback() {
  Serial.println("Should save config");
  shouldRestart = true;
}

void setupWiFi() {
    WiFiManager wm;
    // wm.resetSettings(); // 调试时取消注释可清除保存的WiFi信息
    
    wm.setSaveConfigCallback(saveConfigCallback);

    // 设置配网超时（可选）
    // wm.setConfigPortalTimeout(180); 
  
    WiFi.mode(WIFI_STA); // 显式设置为 STA 模式，提高连接稳定性
    WiFi.setHostname("MiniITX"); // 设置主机名

    bool res = wm.autoConnect("MiniITX_AP"); // AP 名称
  
    if(!res) {
        Serial.println("Failed to connect");
        // ESP.restart();
    } else {
        Serial.println("WiFi Connected!");
        Serial.print("IP Address: ");
        Serial.println(WiFi.localIP());
        
        if (shouldRestart) {
            Serial.println("New config saved, restarting to clear AsyncTCP state...");
            delay(1000);
            ESP.restart();
        }
    }
}

void resetWiFiSettings() {
    Serial.println("Resetting WiFi Settings...");
    WiFiManager wm;
    wm.resetSettings();
    delay(1000);
    ESP.restart();
}
