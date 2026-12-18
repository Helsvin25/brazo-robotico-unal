#ifndef SYSTEMCONFIG_H
#define SYSTEMCONFIG_H

#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include "driver/pulse_cnt.h"
#include "driver/mcpwm_prelude.h"

enum class MotorDir : uint8_t {
    STOP = 0,
    FORWARD,
    REVERSE
};

struct MotorHWConfig {
    const char* name;
    uint8_t pinCS;
    uint8_t pinIN1;
    uint8_t pinIN2;
    uint8_t pinADC;
    uint8_t pinEncA;
    uint8_t pinEncB;
    float   ppr;
    bool    useMCPWM;
    bool    usePCNT;
    bool    invertMotor; // ÚNICO punto de inversión de giro del motor
    bool    invertEnc;   // ÚNICO punto de inversión de conteo del encoder
};

struct BoardPinsConfig {
    uint8_t  pinSCLK;
    uint8_t  pinSDI;            // MOSI
    uint8_t  pinSDO;            // MISO
    uint8_t  pinPWDN;
    uint8_t  pinNFault;
    uint8_t  pinNSleep;
    uint8_t  pinIman;
    uint8_t  pinLed;
    uint32_t spiFreqHz;
    uint32_t pwmFreqHz;
    uint8_t  ledcResBits;
    uint32_t mcpwmResHz;
    uint32_t mcpwmPeriodTicks;
    int      pcntLimit;
    uint32_t pcntGlitchNs;
    float    drvKIpropi;
    float    rIpropiOhm;
    uint8_t  adcSamples;
    uint32_t serialBauds;
};

class SystemConfig {
public:
    static constexpr int MAX_MOTORS = 5;

    static constexpr uint8_t DRV_REG_FAULT   = 0x00;
    static constexpr uint8_t DRV_REG_DIAG    = 0x01;
    static constexpr uint8_t DRV_REG_IC1_CON = 0x02;
    static constexpr uint8_t DRV_REG_IC3_CON = 0x04;

private:
    struct McpwmAxis {
        mcpwm_oper_handle_t oper  = nullptr;
        mcpwm_cmpr_handle_t cmpr1 = nullptr;
        mcpwm_cmpr_handle_t cmpr2 = nullptr;
        mcpwm_gen_handle_t  gen1  = nullptr;
        mcpwm_gen_handle_t  gen2  = nullptr;
    };

    BoardPinsConfig      _board;
    const MotorHWConfig* _motors;
    int                  _numMotors;
    bool                 _serialVerbose;

    mcpwm_timer_handle_t _mcpwmTimers[2] = { nullptr, nullptr };
    McpwmAxis            _mcpwmAxes[MAX_MOTORS];
    pcnt_unit_handle_t   _pcntUnits[MAX_MOTORS] = { nullptr };

    int          _isrMotorIdx = -1;
    bool         _globalSleep = false;
    bool         _driverAsleep[MAX_MOTORS]      = { false };
    int64_t      _encoderOffsets[MAX_MOTORS]    = { 0 };
    int64_t      _lastSavedEncoders[MAX_MOTORS] = { 0 };
    Preferences  _preferencias;

    static volatile int32_t _isrEncCount;
    static volatile uint8_t _isrPrevState;
    static uint8_t          _isrPinA;
    static uint8_t          _isrPinB;
    static portMUX_TYPE     _isrMux;
    static void IRAM_ATTR   isrEncoderHandler();

    bool serialStart();
    bool GPIOStart();
    bool MCPWMStart();
    bool PCNTStart();
    bool SPIStart();

    void     setMcpwmGenDuty(mcpwm_cmpr_handle_t cmpr, mcpwm_gen_handle_t gen, uint32_t ticks);
    uint16_t drvSpi(uint8_t pinCS, bool isRead, uint8_t regAddr, uint8_t data);
    void     initDriver(int id);

public:
    SystemConfig(const BoardPinsConfig& boardCfg,
                 const MotorHWConfig* motorCfg,
                 int numMotors,
                 bool serialVerbose = true);

    bool start();

    // Actuación y drivers DRV8873S
    void applyMotor(int id, float porcentaje, MotorDir dir);
    void setGlobalSleep(bool sleepEnable);
    void setDriverSleep(int id, bool sleepEnable);
    void clearDriverFaults();
    bool hasDriverFault() const;
    void printDriverDiagnostics();
    void setElectromagnet(bool enabled);

    // Lectura de sensores (ya orientados en marco lógico)
    int64_t getEncoderTicks(int id);
    float   getAngle(int id);
    float   getCurrent(int id);
    float   getMotorPPR(int id) const;
    int     getNumMotors() const { return _numMotors; }

    // Calibración y persistencia NVS
    void zeroEncoder(int id);
    void saveAllPositionsNow();
    void savePositionsPeriodically(unsigned long interval_ms);
    void saveGains(int id, float kp, float ki, float fup, float fdown);
    void loadGains(int id, float &kp, float &ki, float &fup, float &fdown);
};

#endif
