#include <Wire.h>
#include "SSD1306Wire.h"
#include "MAX30105.h"
#include <math.h>
#include "esp_sleep.h"

#define I2C_SDA 21
#define I2C_SCL 22

#define TIMETOBOOT 3000
#define SCALE 88.0
#define SAMPLING 1
#define FINGER_ON 50000
#define MINIMUM_SPO2 80.0
#define MAX_SPO2 100.0
#define MIN_SPO2 80.0
#define SUM_CYCLE 100
#define MAX_BPS 180
#define MIN_BPS 45

SSD1306Wire oled(0x3c, I2C_SDA, I2C_SCL);
MAX30105 sensor;

const uint8_t MAXWAVE = 128;

double aveRed = 0;
double aveIr = 0;
double sumIrRMS = 0;
double sumRedRMS = 0;
double eSpO2 = 95.0;
double fSpO2 = 0.7;
double fRate = 0.95;
double SpO2 = 0;
double Ebpm = 60.0;
uint32_t ir, red;
unsigned int loopCnt = 0;

long lastFingerDetectedTime = 0;
const long DEEP_SLEEP_TIMEOUT = 300000;

volatile unsigned long lastBeatDetectedMillis = 0;

class MAFilter
{
public:
    MAFilter() : index(0), sum(0)
    {
        for (int i = 0; i < 4; i++)
            values[i] = 0;
    }
    int16_t filter(int16_t value)
    {
        sum -= values[index];
        values[index] = value;
        sum += value;
        index = (index + 1) % 4;
        return sum / 4;
    }
    void reset()
    {
        index = 0;
        sum = 0;
        for (int i = 0; i < 4; i++)
            values[i] = 0;
    }

private:
    int16_t values[4];
    uint8_t index;
    int32_t sum;
};

class DCFilter
{
public:
    DCFilter() : w(0) {}
    int16_t dc_filter(int32_t x)
    {
        w += ((((int32_t)x) << 8) - w) >> 6;
        return (x - (w >> 8));
    }

private:
    int32_t w;
};

class Waveform
{
public:
    Waveform() { wavep = 0; }
    void record(int waveval)
    {
        waveval = waveval / 8 + 60;
        waveval = waveval < 0 ? 0 : waveval;
        waveform[wavep] = (uint8_t)(waveval > 255 ? 255 : waveval);
        wavep = (wavep + 1) % MAXWAVE;
    }
    void scale()
    {
        uint8_t maxw = 0, minw = 255;
        for (int i = 0; i < MAXWAVE; i++)
        {
            if (waveform[i] > maxw)
                maxw = waveform[i];
            if (waveform[i] < minw)
                minw = waveform[i];
        }
        uint8_t scale8 = (maxw - minw) / 4 + 1;
        uint8_t index = wavep;
        for (int i = 0; i < MAXWAVE; i++)
        {
            int val = ((uint16_t)(waveform[index] - minw) * 8) / scale8;
            val = val * 0.7;
            disp_wave[i] = 60 - val;
            index = (index + 1) % MAXWAVE;
        }
    }
    void draw(uint8_t X)
    {
        for (int i = 0; i < MAXWAVE; i++)
        {
            uint8_t y = disp_wave[i];
            oled.setPixel(X + i, y);
            if (i < MAXWAVE - 1)
            {
                uint8_t nexty = disp_wave[i + 1];
                if (nexty > y)
                {
                    for (uint8_t iy = y + 1; iy < nexty; ++iy)
                        oled.setPixel(X + i, iy);
                }
                else if (nexty < y)
                {
                    for (uint8_t iy = nexty + 1; iy < y; ++iy)
                        oled.setPixel(X + i, iy);
                }
            }
        }
    }
    void reset()
    {
        for (int i = 0; i < MAXWAVE; i++)
        {
            waveform[i] = 0;
            disp_wave[i] = 0;
        }
        wavep = 0;
    }

private:
    uint8_t waveform[MAXWAVE];
    uint8_t disp_wave[MAXWAVE];
    uint8_t wavep = 0;
};

double HRM_estimator(double fir, double aveIr)
{
    static double fbpmrate = 0.95;
    static uint32_t crosstime = 0, crosstime_prev = 0;
    static double bpm = 60.0, ebpm = 60.0;
    static double eir = 0.0, eir_prev = 0.0;
    static double firrate = 0.85;
    eir = eir * firrate + fir * (1.0 - firrate);
    if (((eir - aveIr) * (eir_prev - aveIr) < 0) && ((eir - aveIr) < 0.0))
    {
        crosstime = millis();
        lastBeatDetectedMillis = crosstime;
        if (((crosstime - crosstime_prev) > (60 * 1000 / MAX_BPS)) &&
            ((crosstime - crosstime_prev) < (60 * 1000 / MIN_BPS)))
        {
            bpm = 60.0 * 1000.0 / (double)(crosstime - crosstime_prev);
            ebpm = ebpm * fbpmrate + (1.0 - fbpmrate) * bpm;
        }
        crosstime_prev = crosstime;
    }
    eir_prev = eir;
    return ebpm;
}

double calcSPO2()
{
    if (aveRed == 0 || aveIr == 0)
        return 0;
    double R = (sqrt(sumRedRMS) / aveRed) / (sqrt(sumIrRMS) / aveIr);
#define OFFSET 0.0
    SpO2 = -23.3 * (R - 0.4) + 100 - OFFSET;
    if (SpO2 > 100.0)
        SpO2 = 100.0;
    if (SpO2 < 0.0)
        SpO2 = 0.0;
    eSpO2 = fSpO2 * eSpO2 + (1.0 - fSpO2) * SpO2;
    return eSpO2;
}

Waveform wave;
MAFilter bpmFilter;
MAFilter spo2Filter;
DCFilter dcFilter;

int beatAvg = 0;
int SPO2 = 0, SPO2f = 0;
long lastBeat = 0;
long displaytime = 0;
bool fingerDetected = false, lastFingerState = false;
long fingerDetectedTime = 0;
bool dataReady = false;

void print_digit(int x, int y, long val, char c = ' ', uint8_t field = 3, const int BIG = 2)
{
    uint8_t ff = field;
    do
    {
        char ch = (val != 0) ? val % 10 + '0' : c;
        oled.drawString(x + BIG * (ff - 1) * 6, y, String(ch));
        val = val / 10;
        --ff;
    } while (ff > 0);
}

void resetAllData()
{
    beatAvg = 0;
    SPO2 = 0;
    SPO2f = 0;
    lastBeat = 0;
    fingerDetectedTime = 0;
    dataReady = false;
    wave.reset();
    bpmFilter.reset();
    spo2Filter.reset();
    aveRed = 0;
    aveIr = 0;
    sumIrRMS = 0;
    sumRedRMS = 0;
    eSpO2 = 95.0;
    SpO2 = 0;
    Ebpm = 60.0;
    loopCnt = 0;
    lastBeatDetectedMillis = 0;
}

void draw_oled(int msg) {
    oled.clear();
    oled.setColor(WHITE);
    
    switch (msg) {
        case 0: 
            oled.setFont(ArialMT_Plain_16);
            oled.setTextAlignment(TEXT_ALIGN_CENTER);
            oled.drawString(64, 20, "Device Error");
            oled.setTextAlignment(TEXT_ALIGN_LEFT);
            break;
            
        case 1:
            oled.setFont(ArialMT_Plain_16);
            oled.setTextAlignment(TEXT_ALIGN_CENTER);
            oled.drawString(64, 10, "PLACE YOUR");
            oled.drawString(64, 30, "FINGER");
            oled.setTextAlignment(TEXT_ALIGN_LEFT);
            break;
            
        case 2:
            {
                oled.setFont(ArialMT_Plain_24);
                
                if (beatAvg >= 30 && beatAvg <= 200) {
                    print_digit(0, 0, beatAvg, ' ', 3, 3);
                } else {
                    oled.drawString(0, 0, "---");
                }
                oled.setFont(ArialMT_Plain_10);
                oled.drawString(0, 25, "HR(BPM)");
                
                oled.setFont(ArialMT_Plain_24);
                if (SPO2f >= 70 && SPO2f <= 100) {
                    print_digit(64, 0, SPO2f, ' ', 3, 3);
                } else {
                    oled.drawString(64, 0, "---");
                }
                oled.setFont(ArialMT_Plain_10);
                oled.drawString(64, 25, "SPO2(%)");
                
                wave.draw(0);
            }
            break;
            
        case 3:
            oled.setFont(ArialMT_Plain_16);
            oled.setTextAlignment(TEXT_ALIGN_CENTER);
            oled.drawString(64, 10, "Pulse");
            oled.drawString(64, 30, "Oximeter");
            oled.setTextAlignment(TEXT_ALIGN_LEFT);
            break;
            
        case 4:
            oled.setFont(ArialMT_Plain_16);
            oled.setTextAlignment(TEXT_ALIGN_CENTER);
            oled.drawString(64, 10, "DETECTING");
            oled.drawString(64, 30, "PLEASE WAIT");
            oled.setTextAlignment(TEXT_ALIGN_LEFT);
            break;
    }
    oled.display();
}


void initSensor()
{
    uint8_t ledBrightness = 0x7F;
    uint8_t sampleAverage = 4;
    uint8_t ledMode = 2;
    int sampleRate = 200;
    int pulseWidth = 411;
    int adcRange = 16384;
    sensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
}

void setup(void)
{
    Serial.begin(115200);
    oled.init();
    oled.flipScreenVertically();
    oled.setFont(ArialMT_Plain_10);
    oled.clear();
    draw_oled(3);
    delay(2000);

    Wire.begin(I2C_SDA, I2C_SCL);
    if (!sensor.begin(Wire, I2C_SPEED_FAST))
    {
        Serial.println("MAX30102 not found!");
        draw_oled(0);
        while (1)
            ;
    }
    initSensor();
    Serial.println("Ready!");
    resetAllData();
}

void loop()
{
    sensor.check();
    long now = millis();
    int irValue = sensor.getIR();
    int redValue = sensor.getRed();

    fingerDetected = (irValue > FINGER_ON);

    if (fingerDetected){
        lastFingerDetectedTime = now;
    }   

    if (fingerDetected && !lastFingerState)
    {
        fingerDetectedTime = now;
        dataReady = false;
        resetAllData();
    }
    if (!fingerDetected && lastFingerState)
    {
        resetAllData();
    }
    lastFingerState = fingerDetected;

    if (!fingerDetected)
    {
        draw_oled(1);
        delay(100);
    }
    else
    {
        loopCnt++;
        double fred = (double)redValue;
        double fir = (double)irValue;
        aveRed = aveRed * fRate + fred * (1.0 - fRate);
        aveIr = aveIr * fRate + fir * (1.0 - fRate);
        sumRedRMS += (fred - aveRed) * (fred - aveRed);
        sumIrRMS += (fir - aveIr) * (fir - aveIr);
        Ebpm = HRM_estimator(fir, aveIr);
        wave.record(dcFilter.dc_filter(irValue));
        if ((loopCnt % SUM_CYCLE) == 0)
        {
            double rawSPO2 = calcSPO2();
            if (irValue < FINGER_ON)
                eSpO2 = MINIMUM_SPO2;
            if (rawSPO2 >= 70 && rawSPO2 <= 100)
            {
                SPO2 = spo2Filter.filter((int)rawSPO2);
                SPO2f = SPO2;
            }
            if (Ebpm >= 30 && Ebpm <= 200)
            {
                beatAvg = bpmFilter.filter((int)Ebpm);
            }
            Serial.printf("BPM:%d SPO2:%d IR:%d Red:%d\n", beatAvg, SPO2, irValue, redValue);
            sumRedRMS = 0.0;
            sumIrRMS = 0.0;
            loopCnt = 0;
        }
        if (!dataReady && (now - fingerDetectedTime) > 3000)
        {
            dataReady = true;
        }
        if (now - displaytime > 50)
        {
            displaytime = now;
            if (dataReady && beatAvg > 0)
                draw_oled(2);
            else
                draw_oled(4);
            wave.scale();
        }
        sensor.nextSample();
    }

    if (!fingerDetected && (now - lastFingerDetectedTime) > DEEP_SLEEP_TIMEOUT) {
        Serial.println("No finger detected for 5 minutes. Entering deep sleep...");
        esp_deep_sleep_start();
    }

    delay(10);
}
