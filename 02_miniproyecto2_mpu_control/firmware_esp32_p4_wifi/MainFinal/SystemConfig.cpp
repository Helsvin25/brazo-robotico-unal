#include "SystemConfig.h"
#include <cmath>

static const int8_t QEM_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

volatile int32_t SystemConfig::_isrEncCount = 0;
volatile uint8_t SystemConfig::_isrPrevState = 0;
uint8_t          SystemConfig::_isrPinA = 47;
uint8_t          SystemConfig::_isrPinB = 48;
portMUX_TYPE     SystemConfig::_isrMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR SystemConfig::isrEncoderHandler() {
    uint8_t a    = digitalRead(_isrPinA);
    uint8_t b    = digitalRead(_isrPinB);
    uint8_t curr = (a << 1) | b;

    portENTER_CRITICAL_ISR(&_isrMux);
    _isrEncCount += QEM_TABLE[(_isrPrevState << 2) | curr];
    _isrPrevState = curr;
    portEXIT_CRITICAL_ISR(&_isrMux);
}

// ============================================================================
// CONSTRUCTOR E INICIALIZACIÓN
// ============================================================================
SystemConfig::SystemConfig(const BoardPinsConfig& boardCfg,
                           const MotorHWConfig* motorCfg,
                           int numMotors,
                           bool serialVerbose)
    : _board(boardCfg),
      _motors(motorCfg),
      _numMotors(min(numMotors, MAX_MOTORS)),
      _serialVerbose(serialVerbose) {}

bool SystemConfig::start() {
    _preferencias.begin("mr4gdl", false);

    bool ok = true;
    ok &= serialStart();
    ok &= GPIOStart();
    ok &= MCPWMStart();
    ok &= PCNTStart();
    ok &= SPIStart();

    if (_serialVerbose) {
        Serial.println(ok ? F("[+] SystemConfig ESP32-P4 inicializado.")
                          : F("[!] SystemConfig ESP32-P4 inicio con errores."));
    }
    return ok;
}

bool SystemConfig::serialStart() {
    Serial.begin(_board.serialBauds);
    Serial.setTimeout(5);
    delay(250);
    if (_serialVerbose) Serial.println(F("[+] Serial conectado."));
    return true;
}

bool SystemConfig::GPIOStart() {
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    pinMode(_board.pinNFault, INPUT);
    pinMode(_board.pinNSleep, OUTPUT);
    pinMode(_board.pinPWDN,   OUTPUT);
    pinMode(_board.pinIman,   OUTPUT);
    pinMode(_board.pinLed,    OUTPUT);

    digitalWrite(_board.pinNSleep, LOW); // Drivers dormidos durante arranque
    digitalWrite(_board.pinPWDN,   LOW);
    digitalWrite(_board.pinIman,   LOW);
    digitalWrite(_board.pinLed,    HIGH);

    for (int i = 0; i < _numMotors; i++) {
        pinMode(_motors[i].pinCS,  OUTPUT);
        digitalWrite(_motors[i].pinCS, HIGH);
        pinMode(_motors[i].pinADC, INPUT);

        if (!_motors[i].useMCPWM) {
            ledcAttach(_motors[i].pinIN1, _board.pwmFreqHz, _board.ledcResBits);
            ledcAttach(_motors[i].pinIN2, _board.pwmFreqHz, _board.ledcResBits);
            ledcWrite(_motors[i].pinIN1, 0);
            ledcWrite(_motors[i].pinIN2, 0);
        }
    }

    if (_serialVerbose) Serial.println(F("[+] GPIOs, ADC y LEDC listos."));
    return true;
}

// ============================================================================
// MCPWM HARDWARE (GRUPO 0 Y GRUPO 1)
// ============================================================================
void SystemConfig::setMcpwmGenDuty(mcpwm_cmpr_handle_t cmpr, mcpwm_gen_handle_t gen, uint32_t ticks) {
    if (ticks == 0) {
        mcpwm_generator_set_force_level(gen, 0, true);
    } else if (ticks >= _board.mcpwmPeriodTicks) {
        mcpwm_generator_set_force_level(gen, 1, true);
    } else {
        mcpwm_comparator_set_compare_value(cmpr, ticks);
        mcpwm_generator_set_force_level(gen, -1, true);
    }
}

bool SystemConfig::MCPWMStart() {
    for (int g = 0; g < 2; g++) {
        mcpwm_timer_config_t timer_cfg = {};
        timer_cfg.group_id      = g;
        timer_cfg.clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT;
        timer_cfg.resolution_hz = _board.mcpwmResHz;
        timer_cfg.count_mode    = MCPWM_TIMER_COUNT_MODE_UP;
        timer_cfg.period_ticks  = _board.mcpwmPeriodTicks;
        if (mcpwm_new_timer(&timer_cfg, &_mcpwmTimers[g]) != ESP_OK) return false;
    }

    int mcpwmAssigned = 0;
    for (int i = 0; i < _numMotors; i++) {
        if (!_motors[i].useMCPWM) continue;

        int groupId = (mcpwmAssigned < 2) ? 0 : 1; // Primeros 2 -> Grp 0 | Siguientes 2 -> Grp 1
        mcpwmAssigned++;

        mcpwm_operator_config_t oper_cfg = {};
        oper_cfg.group_id = groupId;
        if (mcpwm_new_operator(&oper_cfg, &_mcpwmAxes[i].oper) != ESP_OK) return false;
        if (mcpwm_operator_connect_timer(_mcpwmAxes[i].oper, _mcpwmTimers[groupId]) != ESP_OK) return false;

        mcpwm_comparator_config_t cmpr_cfg = {};
        cmpr_cfg.flags.update_cmp_on_tez = true;
        if (mcpwm_new_comparator(_mcpwmAxes[i].oper, &cmpr_cfg, &_mcpwmAxes[i].cmpr1) != ESP_OK) return false;
        if (mcpwm_new_comparator(_mcpwmAxes[i].oper, &cmpr_cfg, &_mcpwmAxes[i].cmpr2) != ESP_OK) return false;

        mcpwm_generator_config_t gen1_cfg = {};
        gen1_cfg.gen_gpio_num = _motors[i].pinIN1;
        if (mcpwm_new_generator(_mcpwmAxes[i].oper, &gen1_cfg, &_mcpwmAxes[i].gen1) != ESP_OK) return false;

        mcpwm_generator_config_t gen2_cfg = {};
        gen2_cfg.gen_gpio_num = _motors[i].pinIN2;
        if (mcpwm_new_generator(_mcpwmAxes[i].oper, &gen2_cfg, &_mcpwmAxes[i].gen2) != ESP_OK) return false;

        if (mcpwm_generator_set_action_on_timer_event(
                _mcpwmAxes[i].gen1,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) != ESP_OK) return false;
        if (mcpwm_generator_set_action_on_compare_event(
                _mcpwmAxes[i].gen1,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, _mcpwmAxes[i].cmpr1, MCPWM_GEN_ACTION_LOW)) != ESP_OK) return false;

        if (mcpwm_generator_set_action_on_timer_event(
                _mcpwmAxes[i].gen2,
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) != ESP_OK) return false;
        if (mcpwm_generator_set_action_on_compare_event(
                _mcpwmAxes[i].gen2,
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, _mcpwmAxes[i].cmpr2, MCPWM_GEN_ACTION_LOW)) != ESP_OK) return false;

        setMcpwmGenDuty(_mcpwmAxes[i].cmpr1, _mcpwmAxes[i].gen1, 0);
        setMcpwmGenDuty(_mcpwmAxes[i].cmpr2, _mcpwmAxes[i].gen2, 0);
    }

    for (int g = 0; g < 2; g++) {
        if (mcpwm_timer_enable(_mcpwmTimers[g]) != ESP_OK) return false;
        if (mcpwm_timer_start_stop(_mcpwmTimers[g], MCPWM_TIMER_START_NO_STOP) != ESP_OK) return false;
    }

    if (_serialVerbose) Serial.println(F("[+] MCPWM hardware configurado."));
    return true;
}

// ============================================================================
// ENCODERS: PCNT HARDWARE + ISR (SIN PULL-UP POR TXB0108)
// ============================================================================
bool SystemConfig::PCNTStart() {
    for (int i = 0; i < _numMotors; i++) {
        // Estricto INPUT sin pull-up por compatibilidad con TXB0108
        pinMode(_motors[i].pinEncA, INPUT);
        pinMode(_motors[i].pinEncB, INPUT);

        long savedPos = _preferencias.getLong(("E_" + String(i)).c_str(), 0);
        _encoderOffsets[i]    = savedPos;
        _lastSavedEncoders[i] = savedPos;

        if (_motors[i].usePCNT) {
            pcnt_unit_config_t unit_cfg = {};
            unit_cfg.high_limit        = _board.pcntLimit;
            unit_cfg.low_limit         = -_board.pcntLimit;
            unit_cfg.flags.accum_count = true;
            if (pcnt_new_unit(&unit_cfg, &_pcntUnits[i]) != ESP_OK) return false;

            pcnt_glitch_filter_config_t filter_cfg = {};
            filter_cfg.max_glitch_ns = _board.pcntGlitchNs;
            if (pcnt_unit_set_glitch_filter(_pcntUnits[i], &filter_cfg) != ESP_OK) return false;

            pcnt_chan_config_t chan_a_cfg = {};
            chan_a_cfg.edge_gpio_num  = _motors[i].pinEncA;
            chan_a_cfg.level_gpio_num = _motors[i].pinEncB;
            pcnt_channel_handle_t chan_a = nullptr;
            if (pcnt_new_channel(_pcntUnits[i], &chan_a_cfg, &chan_a) != ESP_OK) return false;
            if (pcnt_channel_set_edge_action(
                    chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE) != ESP_OK) return false;
            if (pcnt_channel_set_level_action(
                    chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) return false;

            pcnt_chan_config_t chan_b_cfg = {};
            chan_b_cfg.edge_gpio_num  = _motors[i].pinEncB;
            chan_b_cfg.level_gpio_num = _motors[i].pinEncA;
            pcnt_channel_handle_t chan_b = nullptr;
            if (pcnt_new_channel(_pcntUnits[i], &chan_b_cfg, &chan_b) != ESP_OK) return false;
            if (pcnt_channel_set_edge_action(
                    chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE) != ESP_OK) return false;
            if (pcnt_channel_set_level_action(
                    chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) return false;

            if (pcnt_unit_add_watch_point(_pcntUnits[i],  _board.pcntLimit) != ESP_OK) return false;
            if (pcnt_unit_add_watch_point(_pcntUnits[i], -_board.pcntLimit) != ESP_OK) return false;

            if (pcnt_unit_enable(_pcntUnits[i])      != ESP_OK) return false;
            if (pcnt_unit_clear_count(_pcntUnits[i]) != ESP_OK) return false;
            if (pcnt_unit_start(_pcntUnits[i])       != ESP_OK) return false;
        } else {
            _isrMotorIdx = i;
            _isrPinA     = _motors[i].pinEncA;
            _isrPinB     = _motors[i].pinEncB;

            portENTER_CRITICAL(&_isrMux);
            _isrEncCount  = 0;
            _isrPrevState = (digitalRead(_isrPinA) << 1) | digitalRead(_isrPinB);
            portEXIT_CRITICAL(&_isrMux);

            attachInterrupt(digitalPinToInterrupt(_isrPinA), isrEncoderHandler, CHANGE);
            attachInterrupt(digitalPinToInterrupt(_isrPinB), isrEncoderHandler, CHANGE);
        }
    }

    if (_serialVerbose) Serial.println(F("[+] Encoders (PCNT + ISR) listos y recuperados de NVS."));
    return true;
}

// ============================================================================
// SPI Y DRIVERS DRV8873S
// ============================================================================
bool SystemConfig::SPIStart() {
    SPI.begin(_board.pinSCLK, _board.pinSDO, _board.pinSDI, -1);
    setGlobalSleep(false);
    if (_serialVerbose) Serial.println(F("[+] SPI y drivers DRV8873S (PWM independiente) listos."));
    return true;
}

uint16_t SystemConfig::drvSpi(uint8_t pinCS, bool isRead, uint8_t regAddr, uint8_t data) {
    SPISettings drvSpiSettings(_board.spiFreqHz, MSBFIRST, SPI_MODE1);
    uint8_t cmd = ((isRead ? 1 : 0) << 6) | ((regAddr & 0x1F) << 1);

    SPI.beginTransaction(drvSpiSettings);
    digitalWrite(pinCS, LOW);
    delayMicroseconds(5);
    uint8_t status = SPI.transfer(cmd);
    uint8_t resp   = SPI.transfer(data);
    delayMicroseconds(5);
    digitalWrite(pinCS, HIGH);
    SPI.endTransaction();

    return ((uint16_t)status << 8) | resp;
}

void SystemConfig::initDriver(int id) {
    if (id < 0 || id >= _numMotors) return;
    drvSpi(_motors[id].pinCS, false, DRV_REG_IC3_CON, 0x80);
    drvSpi(_motors[id].pinCS, false, DRV_REG_IC1_CON, _driverAsleep[id] ? 0x03 : 0x01);
}

void SystemConfig::setGlobalSleep(bool sleepEnable) {
    _globalSleep = sleepEnable;
    if (sleepEnable) {
        for (int i = 0; i < _numMotors; i++) applyMotor(i, 0.0f, MotorDir::STOP);
        digitalWrite(_board.pinNSleep, LOW);
    } else {
        digitalWrite(_board.pinNSleep, HIGH);
        delay(15);
        for (int i = 0; i < _numMotors; i++) initDriver(i);
    }
}

void SystemConfig::setDriverSleep(int id, bool sleepEnable) {
    if (id < 0 || id >= _numMotors) return;
    _driverAsleep[id] = sleepEnable;
    if (sleepEnable) {
        applyMotor(id, 0.0f, MotorDir::STOP);
        if (!_globalSleep) drvSpi(_motors[id].pinCS, false, DRV_REG_IC1_CON, 0x03);
    } else {
        if (_globalSleep) setGlobalSleep(false);
        else initDriver(id);
    }
}

void SystemConfig::clearDriverFaults() {
    if (_globalSleep) return;
    for (int i = 0; i < _numMotors; i++) initDriver(i);
}

bool SystemConfig::hasDriverFault() const {
    return (!_globalSleep && digitalRead(_board.pinNFault) == LOW);
}

void SystemConfig::printDriverDiagnostics() {
    if (_globalSleep) {
        Serial.println(F("\n>>> [DIAG] Drivers en SLEEP global."));
        return;
    }
    Serial.println(F("\n--- DIAGNOSTICO SPI DRV8873S ---"));
    for (int i = 0; i < _numMotors; i++) {
        uint16_t st   = drvSpi(_motors[i].pinCS, true, DRV_REG_FAULT, 0x00);
        uint8_t fault = st & 0xFF;
        uint8_t diag  = drvSpi(_motors[i].pinCS, true, DRV_REG_DIAG, 0x00) & 0xFF;
        uint8_t ic1   = drvSpi(_motors[i].pinCS, true, DRV_REG_IC1_CON, 0x00) & 0xFF;
        Serial.printf("  %s (CS=%2d) | St=0x%02X | IC1=0x%02X | FAULT=0x%02X | DIAG=0x%02X",
                      _motors[i].name, _motors[i].pinCS, st >> 8, ic1, fault, diag);
        if (fault & 0x40) Serial.print(" [FAULT]");
        if (fault & 0x20) Serial.print(" [OTW]");
        if (fault & 0x10) Serial.print(" [UVLO]");
        if (fault & 0x08) Serial.print(" [CPUV]");
        if (fault & 0x04) Serial.print(" [OCP]");
        if (fault & 0x02) Serial.print(" [TSD]");
        if (fault & 0x01) Serial.print(" [OLD]");
        Serial.println();
    }
}

void SystemConfig::setElectromagnet(bool enabled) {
    digitalWrite(_board.pinIman, enabled ? HIGH : LOW);
}

// ============================================================================
// LECTURA DE SENSORES (ÚNICO PUNTO DE INVERSIÓN DE ENCODER)
// ============================================================================
int64_t SystemConfig::getEncoderTicks(int id) {
    if (id < 0 || id >= _numMotors) return 0;

    int32_t raw = 0;
    if (_motors[id].usePCNT && _pcntUnits[id] != nullptr) {
        int count = 0;
        pcnt_unit_get_count(_pcntUnits[id], &count);
        raw = (int32_t)count;
    } else if (id == _isrMotorIdx) {
        portENTER_CRITICAL(&_isrMux);
        raw = _isrEncCount;
        portEXIT_CRITICAL(&_isrMux);
    }

    if (_motors[id].invertEnc) raw = -raw;
    return static_cast<int64_t>(raw) + _encoderOffsets[id];
}

float SystemConfig::getAngle(int id) {
    if (id < 0 || id >= _numMotors) return 0.0f;
    float ppr = (_motors[id].ppr > 0.0f) ? _motors[id].ppr : 1.0f;
    return (static_cast<float>(getEncoderTicks(id)) / ppr) * (2.0f * static_cast<float>(M_PI));
}

float SystemConfig::getMotorPPR(int id) const {
    if (id < 0 || id >= _numMotors) return 44000.0f;
    return _motors[id].ppr;
}

float SystemConfig::getCurrent(int id) {
    if (id < 0 || id >= _numMotors) return 0.0f;
    if (_globalSleep || _driverAsleep[id]) return 0.0f;

    uint8_t n = max<uint8_t>(1, _board.adcSamples);
    uint32_t sum = 0;
    for (uint8_t s = 0; s < n; s++) {
        sum += analogRead(_motors[id].pinADC);
    }
    float v = ((static_cast<float>(sum) / static_cast<float>(n)) / 4095.0f) * 3.3f;
    return (v / _board.rIpropiOhm) * _board.drvKIpropi;
}

// ============================================================================
// ACTUACIÓN DE MOTORES (SLOW DECAY + ÚNICO PUNTO DE INVERSIÓN DE MOTOR)
// ============================================================================
void SystemConfig::applyMotor(int id, float porcentaje, MotorDir dir) {
    if (id < 0 || id >= _numMotors) return;

    porcentaje = constrain(porcentaje, 0.0f, 100.0f);
    bool isStop = (porcentaje <= 0.0f || dir == MotorDir::STOP || _globalSleep || _driverAsleep[id]);

    // Convención P4: FORWARD -> IN1, REVERSE -> IN2 (invertido una sola vez si invertMotor == true)
    bool forwardPhys = (dir == MotorDir::FORWARD);
    if (_motors[id].invertMotor) forwardPhys = !forwardPhys;

    if (_motors[id].useMCPWM) {
        uint32_t ticks    = static_cast<uint32_t>(roundf((porcentaje / 100.0f) * _board.mcpwmPeriodTicks));
        uint32_t invTicks = _board.mcpwmPeriodTicks - ticks;
        if (isStop || ticks == 0) {
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr1, _mcpwmAxes[id].gen1, 0);
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr2, _mcpwmAxes[id].gen2, 0);
        } else if (forwardPhys) {
            // Slow Decay: IN1=HIGH, IN2=PWM invertido
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr1, _mcpwmAxes[id].gen1, _board.mcpwmPeriodTicks);
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr2, _mcpwmAxes[id].gen2, invTicks);
        } else {
            // Slow Decay: IN2=HIGH, IN1=PWM invertido
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr2, _mcpwmAxes[id].gen2, _board.mcpwmPeriodTicks);
            setMcpwmGenDuty(_mcpwmAxes[id].cmpr1, _mcpwmAxes[id].gen1, invTicks);
        }
    } else {
        int maxDuty = (1 << _board.ledcResBits) - 1;
        int duty    = static_cast<int>(roundf((porcentaje / 100.0f) * maxDuty));
        int invDuty = maxDuty - duty;
        if (isStop || duty == 0) {
            ledcWrite(_motors[id].pinIN1, 0);
            ledcWrite(_motors[id].pinIN2, 0);
        } else if (forwardPhys) {
            ledcWrite(_motors[id].pinIN1, maxDuty);
            ledcWrite(_motors[id].pinIN2, invDuty);
        } else {
            ledcWrite(_motors[id].pinIN2, maxDuty);
            ledcWrite(_motors[id].pinIN1, invDuty);
        }
    }
}

// ============================================================================
// CALIBRACIÓN Y PERSISTENCIA NVS
// ============================================================================
void SystemConfig::zeroEncoder(int id) {
    if (id < 0 || id >= _numMotors) return;

    if (_motors[id].usePCNT && _pcntUnits[id] != nullptr) {
        pcnt_unit_clear_count(_pcntUnits[id]);
    } else if (id == _isrMotorIdx) {
        portENTER_CRITICAL(&_isrMux);
        _isrEncCount = 0;
        portEXIT_CRITICAL(&_isrMux);
    }

    _encoderOffsets[id]    = 0;
    _lastSavedEncoders[id] = 0;
    _preferencias.putLong(("E_" + String(id)).c_str(), 0);
}

void SystemConfig::saveAllPositionsNow() {
    for (int i = 0; i < _numMotors; i++) {
        int64_t currentCount = getEncoderTicks(i);
        if (currentCount != _lastSavedEncoders[i]) {
            _preferencias.putLong(("E_" + String(i)).c_str(), static_cast<long>(currentCount));
            _lastSavedEncoders[i] = currentCount;
        }
    }
}

void SystemConfig::savePositionsPeriodically(unsigned long interval_ms) {
    static unsigned long lastSaveTime = 0;
    if (millis() - lastSaveTime >= interval_ms) {
        lastSaveTime = millis();
        saveAllPositionsNow();
    }
}

void SystemConfig::saveGains(int id, float kp, float ki, float fup, float fdown) {
    String base = "G" + String(id) + "_";
    _preferencias.putFloat((base + "P").c_str(), kp);
    _preferencias.putFloat((base + "I").c_str(), ki);
    _preferencias.putFloat((base + "U").c_str(), fup);
    _preferencias.putFloat((base + "D").c_str(), fdown);
}

void SystemConfig::loadGains(int id, float &kp, float &ki, float &fup, float &fdown) {
    String base = "G" + String(id) + "_";
    kp    = _preferencias.getFloat((base + "P").c_str(), kp);
    ki    = _preferencias.getFloat((base + "I").c_str(), ki);
    fup   = _preferencias.getFloat((base + "U").c_str(), fup);
    fdown = _preferencias.getFloat((base + "D").c_str(), fdown);
}