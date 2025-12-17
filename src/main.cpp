#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "INA3221.h"
#include "SparkFunTMP102.h"
#include "wifi_setup.h"

// ---------------------------------------------------------------------------
// 硬件引脚定义
// ---------------------------------------------------------------------------
#define I2C1_SDA 25
#define I2C1_SCL 26
#define I2C2_SDA 21
#define I2C2_SCL 22
#define NTC_PIN 36 
#define FAN_PWM_PIN 33 

// 风扇温控参数
#define FAN_TEMP_MIN 30.0f 
#define FAN_PWM_MIN  128   

// 可调参数 (默认值)
float settingFanTempMax = 50.0f; 
int settingFanMaxDuty = 255;
bool settingFanAuto = true;
int loopDelayMs = 500; // Default 2Hz   

// ---------------------------------------------------------------------------
// I2C 设备地址
// ---------------------------------------------------------------------------
#define INA3221_ADDR_1 0x41
#define TMP102_ADDR_1  0x48
#define INA3221_ADDR_2 0x43
#define TMP102_ADDR_2  0x48 

// ---------------------------------------------------------------------------
// 参数配置
// ---------------------------------------------------------------------------
#define SHUNT_R 0.005f
#define NTC_SERIES_RESISTOR 100000.0f 
#define NTC_NOMINAL_R       100000.0f 
#define NTC_NOMINAL_T       25.0f     
#define NTC_B_VALUE         3950.0f   
#define ADC_VREF            3.3f      

// ---------------------------------------------------------------------------
// 全局对象
// ---------------------------------------------------------------------------
INA3221 ina1(INA3221_ADDR_1, &Wire);
INA3221 ina2(INA3221_ADDR_2, &Wire1);

TMP102 tmp102_1;
TMP102 tmp102_2;

AsyncWebServer server(80);
bool shouldResetWiFi = false;

// ---------------------------------------------------------------------------
// 数据存储结构
// ---------------------------------------------------------------------------
struct Stats {
    float current = 0;
    float min = 999.0;
    float max = -999.0;
    double sum = 0;
    uint32_t count = 0;

    void update(float val) {
        if (val < -100) return; // Ignore errors
        current = val;
        if (val < min) min = val;
        if (val > max) max = val;
        sum += val;
        count++;
    }
    float avg() { return count > 0 ? (float)(sum / count) : 0.0f; }
};

struct SensorData {
    float bus1_v[3];
    float bus1_c[3];
    float bus1_p[3];
    Stats bus1_p_stats[3]; // Power stats for Bus 1

    float bus2_v[3];
    float bus2_c[3];
    float bus2_p[3];
    Stats bus2_p_stats[3]; // Power stats for Bus 2
    
    Stats temp1; // Case (Bus 1)
    Stats temp2; // Power Mod (Bus 2)
    Stats ntc;   // Power (Bus 1)
    
    int fan_pwm;
    float fan_pct;
} sensors;

// ---------------------------------------------------------------------------
// 网页内容 (HTML/CSS/JS)
// ---------------------------------------------------------------------------
const char index_html[] PROGMEM = R"rawliteral(
    <!DOCTYPE html>
    <html lang="zh-CN">
    <head>
      <meta charset="UTF-8">
      <meta name="viewport" content="width=device-width, initial-scale=1">
      <title>MiniITX 监控面板</title>
      <style>
        :root { 
            --bg-color: #121212; 
            --card-bg: #1e1e1e; 
            --text-color: #e0e0e0; 
            --accent-color: #03dac6; 
            --warn-color: #cf6679; 
            --primary-color: #bb86fc; 
            --border-color: #333;
        }
        [data-theme="light"] {
            --bg-color: #f5f5f5;
            --card-bg: #ffffff;
            --text-color: #333333;
            --accent-color: #009688;
            --warn-color: #b00020;
            --primary-color: #6200ee;
            --border-color: #e0e0e0;
        }
        body { font-family: 'Segoe UI', Roboto, Helvetica, Arial, sans-serif; background-color: var(--bg-color); color: var(--text-color); margin: 0; padding: 20px; transition: background-color 0.3s, color 0.3s; }
        
        .header-bar { display: flex; justify-content: space-between; align-items: center; margin: 0 auto 20px; max-width: 1400px; background: var(--card-bg); border-radius: 12px; padding: 12px 16px; box-shadow: 0 4px 10px rgba(0,0,0,0.18); border: 1px solid var(--border-color); gap: 12px; }
        h1 { margin: 0; color: var(--primary-color); font-size: 1.9em; }
        .wifi-info { display: inline-flex; align-items: center; gap: 10px; font-size: 1.05em; color: #aab; font-weight: 600; padding: 6px 10px; border: 1px solid var(--border-color); border-radius: 10px; background: rgba(255,255,255,0.02); box-shadow: inset 0 0 0 1px rgba(0,0,0,0.08); }
        .wifi-info span { display: inline-flex; align-items: center; gap: 8px; }
        .theme-toggle { background: none; border: 1px solid var(--text-color); color: var(--text-color); padding: 5px 10px; border-radius: 20px; cursor: pointer; font-size: 1.2em; }
        .refresh-group { display: inline-flex; align-items: center; gap: 6px; background: rgba(255,255,255,0.03); padding: 6px 8px; border-radius: 12px; border: 1px solid var(--border-color); }
        .refresh-label { font-size: 0.9em; color: #999; }
        .refresh-btn { background: rgba(255,255,255,0.05); border: 1px solid var(--border-color); color: var(--text-color); padding: 4px 10px; border-radius: 8px; cursor: pointer; font-size: 0.85em; margin: 0; transition: all 0.2s; }
        .refresh-btn:hover { border-color: var(--primary-color); color: var(--primary-color); }
        .refresh-btn.active { background: var(--primary-color); color: #fff; border-color: var(--primary-color); box-shadow: 0 0 0 1px rgba(0,0,0,0.12); }
        .refresh-btn.active { background: var(--primary-color); color: #fff; border-color: var(--primary-color); }
        
        .status-bar { text-align: center; margin-bottom: 30px; font-size: 0.9em; color: #888; background: var(--card-bg); padding: 10px; border-radius: 8px; box-shadow: 0 2px 4px rgba(0,0,0,0.1); }
        .container { display: grid; grid-template-columns: repeat(auto-fit, minmax(450px, 1fr)); gap: 20px; max-width: 1400px; margin: 0 auto; }
        .card { background-color: var(--card-bg); border-radius: 12px; padding: 20px; box-shadow: 0 4px 6px rgba(0,0,0,0.1); transition: transform 0.2s, background-color 0.3s; }
        .card:hover { transform: translateY(-2px); }
        
        .card-header { font-size: 1.3em; font-weight: 600; margin-bottom: 20px; border-bottom: 2px solid var(--border-color); padding-bottom: 10px; color: var(--accent-color); display: flex; justify-content: space-between; align-items: center; }
        .sub-header { font-size: 0.8em; color: #888; font-weight: normal; font-weight: bold; }
        
        .channel-group { margin-bottom: 15px; padding: 10px; background: rgba(128,128,128,0.05); border-radius: 8px; }
        .channel-grid { display: grid; grid-template-columns: 1.08fr 1fr; grid-template-rows: auto 1fr; gap: 8px 15px; align-items: stretch; }
        .channel-title { font-weight: bold; color: var(--primary-color); font-size: 1.1em; align-self: start; grid-column: 1; grid-row: 1; }
        .channel-meta { display: flex; flex-direction: column; justify-content: space-between; gap: 4px; grid-column: 1; grid-row: 2; }
        .channel-stats { margin-top: 5px; font-size: 0.75em; color: #666; display: flex; justify-content: space-between; font-weight: bold; }
        .data-row { display: flex; justify-content: space-between; align-items: center; margin-bottom: 4px; font-size: 0.95em; }
        .label { color: #888 font-weight: bold; }
        .value { font-family: 'Consolas', 'Monaco', monospace; font-weight: bold; font-size: 1.1em; }
        .unit { font-size: 0.8em; color: #666; margin-left: 4px; }
        
        .chart-container { position: relative; width: 100%; background: rgba(0,0,0,0.2); border: 1px solid var(--border-color); border-radius: 4px; overflow: hidden; display: flex; align-self: stretch; min-height: 140px; grid-column: 2; grid-row: 1 / span 2; }
        .chart-grid { position: absolute; top: 0; left: 0; width: 100%; height: 100%; pointer-events: none; background-image: linear-gradient(rgba(255,255,255,0.05) 1px, transparent 1px), linear-gradient(90deg, rgba(255,255,255,0.05) 1px, transparent 1px); background-size: 20px 20px; }
        canvas { width: 100%; height: 100%; position: relative; z-index: 1; }
    
        .sensors-row { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-top: 18px; border-top: 1px solid var(--border-color); padding-top: 12px; align-items: stretch; }
        .sensor-block { flex: 1; background: rgba(128,128,128,0.05); padding: 10px 12px 6px; border-radius: 8px; text-align: center; display: flex; flex-direction: column; align-items: center; gap: 6px; height: 100%; min-height: 180px; justify-content: space-between; }
        .sensor-label { font-size: 1.5em; color: #888; margin: 0; font-weight: bold; padding: 8px 0px 12px; }
        .sensor-main { font-size: 3.0em; font-weight: 700; margin: 0; line-height: 1.1; display: inline-flex; justify-content: center; align-items: center; gap: 4px; }
        .sensor-stats { font-size: 1.0em; color: #666; display: flex; flex-direction: column; gap: 0px; margin-top: auto; align-self: stretch; font-weight: bold; padding: 6px 0px 0px;}
        .stat-item { display: flex; justify-content: center; align-items: baseline; gap: 0; padding: 0; font-weight: bold; }
        .stat-item span:first-child { margin-right: 50px; }
        .fan-block { flex: 2; display: grid; grid-template-columns: 1fr 1fr; grid-template-rows: auto auto auto auto; column-gap: 12px; row-gap: 6px; padding: 8px 10px; align-items: center; }
        .fan-row-label { grid-column: 1; grid-row: 1; align-self: center; font-size: 1.5em; color: #888; padding: 0px 0px 0px; font-weight: bold; }
        .fan-row-mode { grid-column: 2; grid-row: 1; align-self: center; font-size: 1.5em; }
        .fan-row-main { grid-column: 1; grid-row: 2; height: 100%; display: flex; align-items: center; justify-content: center; padding: 0 0 15px; }
        .fan-row-maxspd { grid-column: 2; grid-row: 2; align-self: center; }
        .fan-row-pwm { grid-column: 1; grid-row: 3; align-self: center; font-size: 1.0em; color: #888; font-weight: bold; }
        .fan-row-maxtemp-label { grid-column: 2; grid-row: 3; align-self: center; }
        .fan-row-bar { grid-column: 1; grid-row: 4; align-self: center; width: 100%; height: 23px; }
        .fan-row-maxtemp-slider { grid-column: 2; grid-row: 4; align-self: center; width: 100%; }
        .fan-row-maxspd, .fan-row-maxtemp-slider { display: flex; flex-direction: column; gap: 4px; }

        .fan-setting-label { font-size: 1.0em; color: #aaa; display: flex; justify-content: space-between; align-items: center; gap: 6px; font-weight: bold; }
        .fan-setting-val { font-weight: bold; color: var(--text-color); }
        
        .fan-bar-bg { width: 100%; background: #333; height: 8px; border-radius: 4px; margin-top: 8px; overflow: hidden; }
        .fan-bar-fill { height: 100%; background: var(--accent-color); transition: width 0.5s; }
        
        /* Slider Styling */
        .styled-slider { -webkit-appearance: none; appearance: none; width: 100%; background: transparent; margin: 4px 0; height: 14px; }
        .styled-slider::-webkit-slider-runnable-track { height: 8px; cursor: pointer; background: linear-gradient(90deg, var(--accent-color), var(--primary-color)); border-radius: 10px; box-shadow: inset 0 0 0 1px rgba(0,0,0,0.25); }
        .styled-slider::-moz-range-track { height: 8px; cursor: pointer; background: linear-gradient(90deg, var(--accent-color), var(--primary-color)); border-radius: 10px; box-shadow: inset 0 0 0 1px rgba(0,0,0,0.25); }
        .styled-slider::-webkit-slider-thumb { -webkit-appearance: none; height: 18px; width: 18px; border-radius: 50%; background: #fff; box-shadow: 0 4px 8px rgba(0,0,0,0.35); margin-top: -5px; border: 2px solid var(--accent-color); }
        .styled-slider::-moz-range-thumb { height: 18px; width: 18px; border-radius: 50%; background: #fff; box-shadow: 0 4px 8px rgba(0,0,0,0.35); border: 2px solid var(--accent-color); }
        .styled-slider:focus { outline: none; }
        
        .highlight { color: var(--accent-color); }
      </style>
    </head>
    <body>
      <div class="header-bar">
                <div style="display: flex; align-items: center; gap: 16px;">
                        <h1>MiniITX 监控中心</h1>
                        <div class="wifi-info">
                            <span>WiFi <span id="ssid" class="highlight">--</span></span>
                            <span>IP <span id="ip" class="highlight">--</span></span>
                            <span>信号 <span id="rssi" class="highlight">--</span> dBm</span>
                        </div>
                </div>
                <div style="display: flex; align-items: center; gap: 10px;">
                    <div class="refresh-group">
                            <span class="refresh-label">刷新率</span>
                            <button class="refresh-btn" onclick="setRefreshRate(100)">10Hz</button>
                            <button class="refresh-btn" onclick="setRefreshRate(200)">5Hz</button>
                            <button class="refresh-btn active" onclick="setRefreshRate(500)">2Hz</button>
                            <button class="refresh-btn" onclick="setRefreshRate(1000)">1Hz</button>
                    </div>
                    <button class="theme-toggle" onclick="resetWiFi()" title="重置WiFi" style="margin-right: 4px; border-color: var(--warn-color); color: var(--warn-color);">⚠</button>
                    <button class="theme-toggle" onclick="toggleTheme()" title="切换主题">◑</button>
                </div>
      </div>
    
      <div class="container">
        <!-- Card 1: System Power -->
        <div class="card">
          <div class="card-header">
            <span>系统功耗</span>
            <span class="sub-header">INA3221 [BUS 1]</span>
          </div>
          <div id="bus1_channels"></div>
          
          <div class="sensors-row">
            <!-- TMP102 (Case) -->
            <div class="sensor-block">
                <div class="sensor-label">机箱温度</div>
                <div class="sensor-main"><span id="temp1">--</span><span class="unit">°C</span></div>
                <div class="sensor-stats">
                    <div class="stat-item"><span>最大:</span> <span id="temp1_max">--</span></div>
                    <div class="stat-item"><span>最小:</span> <span id="temp1_min">--</span></div>
                    <div class="stat-item"><span>平均:</span> <span id="temp1_avg">--</span></div>
                </div>
            </div>
            <!-- NTC (Power) -->
            <div class="sensor-block">
                <div class="sensor-label">电源温度</div>
                <div class="sensor-main" style="color: var(--warn-color);"><span id="ntc">--</span><span class="unit">°C</span></div>
                <div class="sensor-stats">
                    <div class="stat-item"><span>最大:</span> <span id="ntc_max">--</span></div>
                    <div class="stat-item"><span>最小:</span> <span id="ntc_min">--</span></div>
                    <div class="stat-item"><span>平均:</span> <span id="ntc_avg">--</span></div>
                </div>
            </div>
          </div>
        </div>
    
        <!-- Card 2: Motherboard Power -->
        <div class="card">
          <div class="card-header">
            <span>主板功耗</span>
            <span class="sub-header">INA3221 [BUS 2]</span>
          </div>
          <div id="bus2_channels"></div>
          
          <div class="sensors-row">
            <!-- TMP102 (Power Mod) -->
            <div class="sensor-block">
                <div class="sensor-label">供电温度</div>
                <div class="sensor-main"><span id="temp2">--</span><span class="unit">°C</span></div>
                <div class="sensor-stats">
                    <div class="stat-item"><span>最大:</span> <span id="temp2_max">--</span></div>
                    <div class="stat-item"><span>最小:</span> <span id="temp2_min">--</span></div>
                    <div class="stat-item"><span>平均:</span> <span id="temp2_avg">--</span></div>
                </div>
            </div>
            <!-- Fan -->
            <div class="sensor-block fan-block">
                <div class="fan-row-label">风扇状态</div>
                <div class="fan-row-mode">
                    <button id="mode_btn" onclick="toggleFanMode()" style="width: 100%; background:var(--card-bg); border:1px solid var(--accent-color); color:var(--accent-color); border-radius:4px; cursor:pointer; font-size:0.9em; font-weight: bold; padding: 6px 0;">自动模式</button>
                </div>
                <div class="fan-row-main">
                    <div class="sensor-main"><span id="fan_pct">--</span><span class="unit">%</span></div>
                </div>
                <div class="fan-row-maxspd">
                    <div class="fan-setting-label"><span>最大转速</span> <span class="fan-setting-val"><span id="max_spd_val" class="highlight">100</span> %</span></div>
                    <input type="range" id="slider_spd" class="styled-slider" min="50" max="100" step="1" onchange="updateFanSettings()">
                </div>
                <div class="fan-row-pwm">PWM: <span id="fan_pwm">--</span></div>
                <div class="fan-row-maxtemp-label">
                    <div class="fan-setting-label"><span>满速温度</span> <span class="fan-setting-val"><span id="max_temp_val" class="highlight">50</span> °C</span></div>
                </div>
                <div class="fan-row-bar">
                    <div class="fan-bar-bg">
                        <div id="fan_bar" class="fan-bar-fill" style="width: 0%;"></div>
                    </div>
                </div>
                <div class="fan-row-maxtemp-slider">
                    <input type="range" id="slider_temp" class="styled-slider" min="40" max="65" step="1" onchange="updateFanSettings()">
                </div>
            </div>
          </div>
        </div>
      </div>
    
      <script>
        const bus1Labels = ['CPU', 'Motherboard', 'GPU'];
        const bus2Labels = ['12V Bus', '5V Bus', '3.3V Bus'];
        
        let fanAuto = true;
    
        function resetWiFi() {
            if(confirm("确定要重置WiFi设置并重启吗？设备将进入配网模式。")) {
                fetch('/reset_wifi')
                    .then(() => alert("正在重置，请稍后重新连接 WiFi"))
                    .catch(() => alert("请求发送失败，但设备可能正在重启"));
            }
        }
        
        function toggleFanMode() {
            fanAuto = !fanAuto;
            updateFanSettings();
        }
    
        function updateFanSettings() {
            const maxSpd = document.getElementById('slider_spd').value;
            const maxTemp = document.getElementById('slider_temp').value;
            const mode = fanAuto ? 'auto' : 'manual';
            
            // Optimistic UI update
            document.getElementById('max_spd_val').innerText = maxSpd;
            document.getElementById('max_temp_val').innerText = maxTemp;
            document.getElementById('mode_btn').innerText = fanAuto ? "自动模式" : "手动模式";
            
            // Disable temp slider in manual mode
            const tempSlider = document.getElementById('slider_temp');
            tempSlider.disabled = !fanAuto;
            tempSlider.style.opacity = fanAuto ? 1 : 0.3;
            
            fetch(`/set_fan?temp_max=${maxTemp}&speed_max=${maxSpd}&mode=${mode}`)
                .then(res => console.log("Settings updated"))
                .catch(err => console.error("Failed to update settings"));
        }
        
        function toggleTheme() {
            const body = document.body;
            const current = body.getAttribute('data-theme');
            const next = current === 'light' ? 'dark' : 'light';
            body.setAttribute('data-theme', next);
            localStorage.setItem('theme', next);
        }
    
        // Load saved theme
        if(localStorage.getItem('theme') === 'light') {
            document.body.setAttribute('data-theme', 'light');
        }
    
        let refreshInterval = 500;
        let refreshTimer = null;
        const chartHistory = {}; // Stores arrays of power values for charts
    
        function setRefreshRate(ms) {
            refreshInterval = ms;
            if(refreshTimer) clearInterval(refreshTimer);
            refreshTimer = setInterval(updateData, refreshInterval);
            
            // Sync with server
            fetch('/set_rate?ms=' + ms).catch(e => console.log(e));
    
            // Update UI
            document.querySelectorAll('.refresh-btn').forEach(btn => {
                if(btn.innerText.includes(1000/ms + 'Hz')) btn.classList.add('active');
                else btn.classList.remove('active');
            });
        }
    
        function drawChart(canvasId, data) {
            const canvas = document.getElementById(canvasId);
            if(!canvas) return;
            const ctx = canvas.getContext('2d');
            const w = canvas.width = canvas.offsetWidth;
            const h = canvas.height = canvas.offsetHeight;
            
            ctx.clearRect(0, 0, w, h);
            
            if(data.length < 2) return;
            
            // Auto-scale
            let min = Math.min(...data);
            let max = Math.max(...data);
            if(max - min < 1.0) { max += 0.5; min -= 0.5; } // Minimum range
            
            // Add padding (10%)
            const padding = (max - min) * 0.1;
            min -= padding;
            max += padding;
            
            const range = max - min;
            const stepX = w / (data.length - 1);
            
            ctx.beginPath();
            ctx.strokeStyle = getComputedStyle(document.body).getPropertyValue('--accent-color').trim();
            ctx.lineWidth = 2;
            
            data.forEach((val, i) => {
                const x = i * stepX;
                const y = h - ((val - min) / range) * h;
                if(i === 0) ctx.moveTo(x, y);
                else ctx.lineTo(x, y);
            });
            ctx.stroke();
        }
    
        function renderChannels(containerId, labels, dataPrefix, dataObj) {
            const container = document.getElementById(containerId);
            // Only render structure once to avoid flickering charts
            if(container.innerHTML.trim() !== '') return;
    
            let html = '';
            labels.forEach((label, i) => {
                const chartId = `${dataPrefix}_chart_${i}`;
                html += `
                <div class="channel-group">
                    <div class="channel-grid">
                        <div class="channel-title">${label}</div>
                        <div class="channel-meta">
                            <div class="data-row"><span class="label">电压</span><span><span class="value" id="${dataPrefix}_v_${i}">--</span><span class="unit">V</span></span></div>
                            <div class="data-row"><span class="label">电流</span><span><span class="value" id="${dataPrefix}_c_${i}">--</span><span class="unit">A</span></span></div>
                            <div class="data-row"><span class="label">功率</span><span><span class="value" id="${dataPrefix}_p_${i}">--</span><span class="unit">W</span></span></div>
                            <div class="channel-stats">
                                <span>最小: <span id="${dataPrefix}_p_min_${i}">--</span></span>
                                <span>最大: <span id="${dataPrefix}_p_max_${i}">--</span></span>
                                <span>平均: <span id="${dataPrefix}_p_avg_${i}">--</span></span>
                            </div>
                        </div>
                        <div class="chart-container">
                            <div class="chart-grid"></div>
                            <canvas id="${chartId}"></canvas>
                        </div>
                    </div>
                </div>`;
            });
            container.innerHTML = html;
        }
    
        function updateChannelValues(labels, dataPrefix, dataObj) {
            labels.forEach((label, i) => {
                document.getElementById(`${dataPrefix}_v_${i}`).innerText = dataObj[dataPrefix].v[i].toFixed(3);
                document.getElementById(`${dataPrefix}_c_${i}`).innerText = dataObj[dataPrefix].c[i].toFixed(3);
                document.getElementById(`${dataPrefix}_p_${i}`).innerText = dataObj[dataPrefix].p[i].toFixed(3);
                
                document.getElementById(`${dataPrefix}_p_min_${i}`).innerText = dataObj[dataPrefix].p_min[i].toFixed(1);
                document.getElementById(`${dataPrefix}_p_max_${i}`).innerText = dataObj[dataPrefix].p_max[i].toFixed(1);
                document.getElementById(`${dataPrefix}_p_avg_${i}`).innerText = dataObj[dataPrefix].p_avg[i].toFixed(1);
    
                // Update Chart
                const chartId = `${dataPrefix}_chart_${i}`;
                if(!chartHistory[chartId]) chartHistory[chartId] = [];
                chartHistory[chartId].push(dataObj[dataPrefix].p[i]);
                if(chartHistory[chartId].length > 50) chartHistory[chartId].shift(); // Keep last 50 points
                drawChart(chartId, chartHistory[chartId]);
    
                // Calculate Avg from chart history (last 50 points)
                const history = chartHistory[chartId];
                const avg = history.reduce((a, b) => a + b, 0) / history.length;
                document.getElementById(`${dataPrefix}_p_avg_${i}`).innerText = avg.toFixed(1);
            });
        }
    
        function updateTemp(id, data) {
            document.getElementById(id).innerText = data.val.toFixed(1);
            document.getElementById(id + '_min').innerText = data.min.toFixed(1) + '°C';
            document.getElementById(id + '_max').innerText = data.max.toFixed(1) + '°C';
            document.getElementById(id + '_avg').innerText = data.avg.toFixed(1) + '°C';
        }
    
        function updateData() {
          fetch('/data')
            .then(response => response.json())
            .then(data => {
              // WiFi
              document.getElementById('ssid').innerText = data.wifi.ssid;
              document.getElementById('ip').innerText = data.wifi.ip;
              document.getElementById('rssi').innerText = data.wifi.rssi;
    
              // Bus Data
              renderChannels('bus1_channels', bus1Labels, 'bus1', data);
              renderChannels('bus2_channels', bus2Labels, 'bus2', data);
              
              updateChannelValues(bus1Labels, 'bus1', data);
              updateChannelValues(bus2Labels, 'bus2', data);
    
              // Temps
              updateTemp('temp1', data.temp1);
              updateTemp('temp2', data.temp2);
              
              // NTC
              const ntcVal = data.ntc.val;
              if(ntcVal < -100) {
                 document.getElementById('ntc').innerText = "Err";
              } else {
                 updateTemp('ntc', data.ntc);
              }
    
              // Fan
              document.getElementById('fan_pwm').innerText = data.fan.pwm;
              document.getElementById('fan_pct').innerText = data.fan.pct.toFixed(1);
              document.getElementById('fan_bar').style.width = data.fan.pct + '%';
              
              // Sync settings if not interacting (simple check)
              if(document.activeElement.tagName !== 'INPUT') {
                  document.getElementById('slider_spd').value = data.fan.setting_max_pct;
                  document.getElementById('slider_temp').value = data.fan.setting_temp_max;
                  document.getElementById('max_spd_val').innerText = data.fan.setting_max_pct;
                  document.getElementById('max_temp_val').innerText = data.fan.setting_temp_max;
                  
                  fanAuto = data.fan.setting_auto;
                  document.getElementById('mode_btn').innerText = fanAuto ? "自动模式" : "手动模式";
                  document.getElementById('slider_temp').disabled = !fanAuto;
                  document.getElementById('slider_temp').style.opacity = fanAuto ? 1 : 0.3;
              }
            })
            .catch(err => console.error('Error fetching data:', err));
        }
    
        window.onload = () => {
            updateData();
            setRefreshRate(500); // Default 2Hz
        };
      </script>
    </body>
    </html>
)rawliteral";

// ---------------------------------------------------------------------------
// 函数声明
// ---------------------------------------------------------------------------
void readSensors();
float readNTC();
void controlFan();

void setup() {
  Serial.begin(115200);
  Serial.println("\n\n--- MiniITX Control System Starting ---");

  // 1. 初始化 I2C 总线
  if (!Wire.begin(I2C1_SDA, I2C1_SCL)) Serial.println("I2C Bus 1 Begin Failed!");
  if (!Wire1.begin(I2C2_SDA, I2C2_SCL)) Serial.println("I2C Bus 2 Begin Failed!");

  // 2. 初始化 Bus 1 设备
  if (ina1.begin()) {
    ina1.setShuntR(0, SHUNT_R); ina1.setShuntR(1, SHUNT_R); ina1.setShuntR(2, SHUNT_R);
  } else { Serial.println("INA3221 (Bus 1) not found!"); }

  if (tmp102_1.begin(TMP102_ADDR_1, Wire)) {
    tmp102_1.wakeup(); tmp102_1.setConversionRate(2);
  } else { Serial.println("TMP102 (Bus 1) not found!"); }

  // 3. 初始化 Bus 2 设备
  if (ina2.begin()) {
    ina2.setShuntR(0, SHUNT_R); ina2.setShuntR(1, SHUNT_R); ina2.setShuntR(2, SHUNT_R);
  } else { Serial.println("INA3221 (Bus 2) not found!"); }

  if (tmp102_2.begin(TMP102_ADDR_2, Wire1)) {
    tmp102_2.wakeup(); tmp102_2.setConversionRate(2);
  } else { Serial.println("TMP102 (Bus 2) not found!"); }

  // 4. 初始化 NTC ADC
  pinMode(NTC_PIN, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // 5. 初始化风扇 PWM
  pinMode(FAN_PWM_PIN, OUTPUT);
  ledcSetup(0, 50, 8);
  ledcAttachPin(FAN_PWM_PIN, 0);
  ledcWrite(0, 0);

  // 6. WiFiManager 配网
  setupWiFi();
  
  if (MDNS.begin("miniitx")) {
      Serial.println("MDNS responder started");
  }

  // 7. Web Server 配置
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(200, "text/html", index_html);
  });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest *request){
    JsonDocument doc;
    
    // WiFi Info
    JsonObject wifi = doc["wifi"].to<JsonObject>();
    wifi["ssid"] = WiFi.SSID();
    wifi["ip"] = WiFi.localIP().toString();
    wifi["rssi"] = WiFi.RSSI();

    // Bus 1
    JsonObject b1 = doc["bus1"].to<JsonObject>();
    JsonArray b1v = b1["v"].to<JsonArray>();
    JsonArray b1c = b1["c"].to<JsonArray>();
    JsonArray b1p = b1["p"].to<JsonArray>();
    JsonArray b1p_min = b1["p_min"].to<JsonArray>();
    JsonArray b1p_max = b1["p_max"].to<JsonArray>();
    JsonArray b1p_avg = b1["p_avg"].to<JsonArray>();
    for(int i=0; i<3; i++) {
        b1v.add(sensors.bus1_v[i]);
        b1c.add(sensors.bus1_c[i]);
        b1p.add(sensors.bus1_p[i]);
        b1p_min.add(sensors.bus1_p_stats[i].min);
        b1p_max.add(sensors.bus1_p_stats[i].max);
        b1p_avg.add(sensors.bus1_p_stats[i].avg());
    }

    // Bus 2
    JsonObject b2 = doc["bus2"].to<JsonObject>();
    JsonArray b2v = b2["v"].to<JsonArray>();
    JsonArray b2c = b2["c"].to<JsonArray>();
    JsonArray b2p = b2["p"].to<JsonArray>();
    JsonArray b2p_min = b2["p_min"].to<JsonArray>();
    JsonArray b2p_max = b2["p_max"].to<JsonArray>();
    JsonArray b2p_avg = b2["p_avg"].to<JsonArray>();
    for(int i=0; i<3; i++) {
        b2v.add(sensors.bus2_v[i]);
        b2c.add(sensors.bus2_c[i]);
        b2p.add(sensors.bus2_p[i]);
        b2p_min.add(sensors.bus2_p_stats[i].min);
        b2p_max.add(sensors.bus2_p_stats[i].max);
        b2p_avg.add(sensors.bus2_p_stats[i].avg());
    }

    // Temps with stats
    JsonObject t1 = doc["temp1"].to<JsonObject>();
    t1["val"] = sensors.temp1.current;
    t1["min"] = sensors.temp1.min;
    t1["max"] = sensors.temp1.max;
    t1["avg"] = sensors.temp1.avg();

    JsonObject t2 = doc["temp2"].to<JsonObject>();
    t2["val"] = sensors.temp2.current;
    t2["min"] = sensors.temp2.min;
    t2["max"] = sensors.temp2.max;
    t2["avg"] = sensors.temp2.avg();

    JsonObject ntc = doc["ntc"].to<JsonObject>();
    ntc["val"] = sensors.ntc.current;
    ntc["min"] = sensors.ntc.min;
    ntc["max"] = sensors.ntc.max;
    ntc["avg"] = sensors.ntc.avg();
    
    JsonObject fan = doc["fan"].to<JsonObject>();
    fan["pwm"] = sensors.fan_pwm;
    fan["pct"] = sensors.fan_pct;
    fan["setting_temp_max"] = settingFanTempMax;
    fan["setting_max_pct"] = (int)((settingFanMaxDuty / 255.0) * 100);
    fan["setting_auto"] = settingFanAuto;

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
  });

  server.on("/set_fan", HTTP_GET, [](AsyncWebServerRequest *request){
      if (request->hasParam("temp_max")) {
          settingFanTempMax = request->getParam("temp_max")->value().toFloat();
          if(settingFanTempMax < 40) settingFanTempMax = 40;
          if(settingFanTempMax > 65) settingFanTempMax = 65;
      }
      if (request->hasParam("speed_max")) {
          int pct = request->getParam("speed_max")->value().toInt();
          if(pct < 50) pct = 50;
          if(pct > 100) pct = 100;
          settingFanMaxDuty = (int)((pct / 100.0) * 255);
      }
      if (request->hasParam("mode")) {
          String m = request->getParam("mode")->value();
          settingFanAuto = (m == "auto");
      }
      request->send(200, "text/plain", "OK");
  });

  server.on("/set_rate", HTTP_GET, [](AsyncWebServerRequest *request){
      if (request->hasParam("ms")) {
          int ms = request->getParam("ms")->value().toInt();
          if(ms < 100) ms = 100; // Limit max speed to 10Hz
          if(ms > 2000) ms = 2000;
          loopDelayMs = ms;
      }
      request->send(200, "text/plain", "OK");
  });

  server.on("/reset_wifi", HTTP_GET, [](AsyncWebServerRequest *request){
      request->send(200, "text/plain", "Resetting WiFi...");
      shouldResetWiFi = true;
  });

  server.begin();
}

void loop() {
  if (shouldResetWiFi) {
      resetWiFiSettings(); // This will restart the ESP
  }

  readSensors();
  controlFan();
  delay(loopDelayMs);
}

void readSensors() {
    // Bus 1
    for(int i=0; i<3; i++) {
        sensors.bus1_v[i] = ina1.getBusVoltage(i);
        sensors.bus1_c[i] = ina1.getCurrent(i);
        sensors.bus1_p[i] = ina1.getPower(i);
        sensors.bus1_p_stats[i].update(sensors.bus1_p[i]);
    }
    sensors.temp1.update(tmp102_1.readTempC());

    // Bus 2
    for(int i=0; i<3; i++) {
        sensors.bus2_v[i] = ina2.getBusVoltage(i);
        sensors.bus2_c[i] = ina2.getCurrent(i);
        sensors.bus2_p[i] = ina2.getPower(i);
        sensors.bus2_p_stats[i].update(sensors.bus2_p[i]);
    }
    sensors.temp2.update(tmp102_2.readTempC());

    // NTC
    sensors.ntc.update(readNTC());
}

float readNTC() {
    int adcValue = analogRead(NTC_PIN);
    float voltage = adcValue * (ADC_VREF / 4095.0);
    
    if (voltage > 0.1 && voltage < (ADC_VREF - 0.1)) {
        float r_ntc = NTC_SERIES_RESISTOR / (ADC_VREF / voltage - 1.0);
        float steinhart;
        steinhart = r_ntc / NTC_NOMINAL_R;     
        steinhart = log(steinhart);            
        steinhart /= NTC_B_VALUE;              
        steinhart += 1.0 / (NTC_NOMINAL_T + 273.15); 
        steinhart = 1.0 / steinhart;           
        return steinhart - 273.15;   
    }
    return -999.0; // Error value
}

void controlFan() {
    int targetDuty = 0;

    if (!settingFanAuto) {
        // 手动模式：固定为设定的最大转速
        targetDuty = settingFanMaxDuty;
    } else {
        // 自动模式：基于 Bus 2 温度 (sensors.temp2)
        float currentTemp = sensors.temp2.current;
        
        if (currentTemp < FAN_TEMP_MIN) {
            targetDuty = 0;
        } else if (currentTemp >= settingFanTempMax) {
            targetDuty = settingFanMaxDuty;
        } else {
            // 线性插值
            float ratio = (currentTemp - FAN_TEMP_MIN) / (settingFanTempMax - FAN_TEMP_MIN);
            // 映射到 [FAN_PWM_MIN, settingFanMaxDuty]
            // 注意：如果 settingFanMaxDuty 小于 FAN_PWM_MIN (128)，则逻辑上会一直保持 settingFanMaxDuty
            // 但前端限制了最小 50% (128)，所以 settingFanMaxDuty >= 128
            targetDuty = FAN_PWM_MIN + (int)(ratio * (settingFanMaxDuty - FAN_PWM_MIN));
        }
    }
    
    // 安全限制
    if (targetDuty > 255) targetDuty = 255;
    if (targetDuty < 0) targetDuty = 0;
    
    ledcWrite(0, targetDuty);
    sensors.fan_pwm = targetDuty;
    sensors.fan_pct = (targetDuty / 255.0) * 100.0;
}

