#include "MenuManager.h"
#include <cmath>

MenuManager::MenuManager(ControlManager* robotControl,
                         SystemConfig* sistema,
                         const float* limites,
                         unsigned long telemetryMs)
    : _robotControl(robotControl),
      _sistema(sistema),
      limites_corriente(limites),
      telemetryIntervalMs(telemetryMs) {}

void MenuManager::joinSensors(float* q, float* q_dot, float* i_meas, float* v_fuente) {
    sensor_q        = q;
    sensor_q_dot    = q_dot;
    sensor_i_meas   = i_meas;
    sensor_v_fuente = v_fuente;
}

void MenuManager::imprimirTelemetria() {
    unsigned long msActual = millis();
    if (!telemetriaActiva || telemetryIntervalMs == 0 || (msActual - ultimaTelemetria < telemetryIntervalMs)) return;
    ultimaTelemetria = msActual;

    bool hasFault = _sistema && _sistema->hasDriverFault();
    Serial.printf("\n[ESP32-P4 | %s | LazoI: %s]\n",
                  hasFault ? "FAULT!" : "OK",
                  _robotControl->isCurrentLoopEnabled() ? "ON" : "FF");

    for (int i = 0; i < 4; i++) {
        float angDeg = sensor_q[i] * 180.0f / static_cast<float>(PI);
        Serial.printf("  M%d | Ang: %7.2f deg | Vel: %6.3f rad/s | TauRef: %5.2f Nm | I: %+5.2f A (Ref: %+5.2f A)\n",
                      i + 1, angDeg, sensor_q_dot[i],
                      _robotControl->getTorqueRef(i),
                      sensor_i_meas[i], _robotControl->getCurrentRef(i));
    }
    if (_sistema && _sistema->getNumMotors() >= 5) {
        float m5Deg = _sistema->getAngle(4) * 180.0f / static_cast<float>(PI);
        Serial.printf("  M5 | Ang: %7.2f deg | I: %5.2f A\n", m5Deg, _sistema->getCurrent(4));
    }
}

void MenuManager::revisarColisiones() {
    unsigned long msActual = millis();
    if (msActual - ultimaRevisionColision < 25) return;
    ultimaRevisionColision = msActual;

    if (limites_corriente && sensor_i_meas) {
        for (int i = 0; i < 4; i++) {
            if (std::abs(sensor_i_meas[i]) > limites_corriente[i]) {
                _robotControl->stopRobot();
                Serial.printf("\n[!] ALARMA DE COLISION M%d | Corriente: %+.2f A (Lim: %.2f A). Robot detenido.\n",
                              i + 1, sensor_i_meas[i], limites_corriente[i]);
                return;
            }
        }
    }

    if (_sistema && _sistema->hasDriverFault()) {
        if (!faultReported) {
            faultReported = true;
            _robotControl->stopRobot();
            Serial.println(F("\n[!] ALARMA HARDWARE DRV8873S (NFAULT). Envia 'DIAG' o 'CLEAR'."));
        }
    } else {
        faultReported = false;
    }
}

void MenuManager::procesarComandosSeriales() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (_cmdIdx > 0) {
                _cmdBuf[_cmdIdx] = '\0';
                _cmdIdx = 0;
                ejecutarComando(String(_cmdBuf));
            }
        } else if (_cmdIdx < sizeof(_cmdBuf) - 1) {
            _cmdBuf[_cmdIdx++] = c;
        }
    }
}

void MenuManager::ejecutarComando(String cmd) {
    cmd.trim();
    cmd.toUpperCase();
    if (cmd.length() == 0) return;

    // ==========================================
    // SISTEMA, DRIVERS DRV8873S Y DEBUG
    // ==========================================
    if (cmd == "S" || cmd == "STOP") {
        _robotControl->stopRobot();
        Serial.println(F("\n[!!!] PARADA DE EMERGENCIA EJECUTADA Y POSICION GUARDADA [!!!]"));
    }
    else if (cmd == "P") {
        telemetriaActiva = !telemetriaActiva;
        Serial.printf(">> Telemetria: %s\n", telemetriaActiva ? "ACTIVA" : "PAUSADA");
    }
    else if (cmd == "D") {
        Serial.println(F("\n--- DEBUG CORRIENTES ---"));
        for (int i = 0; i < 4; i++) {
            Serial.printf("  M%d | I_filt: %+.3f A | I_raw: %.3f A | I_ref: %+.3f A\n",
                          i + 1, sensor_i_meas[i], _sistema->getCurrent(i), _robotControl->getCurrentRef(i));
        }
    }
    else if (cmd == "DIAG") {
        _sistema->printDriverDiagnostics();
    }
    else if (cmd == "CLEAR" || cmd == "CLR") {
        _sistema->clearDriverFaults();
        faultReported = false;
        Serial.println(F(">> Fallas DRV8873S limpiadas por SPI."));
    }
    else if (cmd.startsWith("SLEEP ")) {
        int m = cmd.substring(6).toInt();
        if (m >= 1 && m <= _sistema->getNumMotors()) {
            _robotControl->setMotor(m - 1, 0.0f, 'S');
            _sistema->setDriverSleep(m - 1, true);
            Serial.printf(">> Driver M%d en SLEEP individual.\n", m);
        } else {
            Serial.println(F("[-] Uso: SLEEP o SLEEP <1..5>"));
        }
    }
    else if (cmd == "SLEEP") {
        _robotControl->stopRobot();
        _sistema->setGlobalSleep(true);
        Serial.println(F(">> Drivers DRV8873S en SLEEP global."));
    }
    else if (cmd.startsWith("WAKE ")) {
        int m = cmd.substring(5).toInt();
        if (m >= 1 && m <= _sistema->getNumMotors()) {
            _sistema->setDriverSleep(m - 1, false);
            Serial.printf(">> Driver M%d despierto.\n", m);
        } else {
            Serial.println(F("[-] Uso: WAKE o WAKE <1..5>"));
        }
    }
    else if (cmd == "WAKE") {
        _sistema->setGlobalSleep(false);
        Serial.println(F(">> Drivers DRV8873S despiertos."));
    }
    else if (cmd == "CALI") {
        _robotControl->calibrateCurrentSensors(64);
    }
    else if (cmd.startsWith("CLOOP ")) {
        int en = cmd.substring(6).toInt();
        _robotControl->setCurrentLoopEnabled(en != 0);
        Serial.printf(">> Lazo cerrado de corriente: %s\n", (en != 0) ? "ON" : "OFF (Solo FF)");
    }
    else if (cmd.startsWith("ICAL ")) {
        int id;
        float sc, off;
        if (sscanf(cmd.c_str(), "ICAL %d %f %f", &id, &sc, &off) == 3 && id >= 1 && id <= 4) {
            _robotControl->setCurrentCalibration(id - 1, sc, off);
            Serial.printf(">> IPROPI M%d calibrado: scale=%.3f, offset=%.3f A\n", id, sc, off);
        } else {
            Serial.println(F("[-] Uso: ICAL <1..4> <scale> <offset_A>"));
        }
    }

    // ==========================================
    // ELECTROIMÁN (PIN_IMAN = 53) Y CERO ENCODERS
    // ==========================================
    else if (cmd == "E1" || cmd == "EH") {
        _sistema->setElectromagnet(true);
        Serial.println(F(">> Electroiman (PIN_IMAN): ACTIVADO"));
    }
    else if (cmd == "E0" || cmd == "ED") {
        _sistema->setElectromagnet(false);
        Serial.println(F(">> Electroiman (PIN_IMAN): DESACTIVADO"));
    }
    else if (cmd == "Z" || cmd == "Z0" || cmd == "ZA") {
        _robotControl->zeroJoint(-1);
        Serial.println(F(">> Todos los encoders puestos en cero (Kalman reiniciado)."));
    }
    else if (cmd.startsWith("Z") && cmd.length() == 2 && isDigit(cmd.charAt(1))) {
        int id = cmd.charAt(1) - '1';
        if (id >= 0 && id < _sistema->getNumMotors()) {
            _robotControl->zeroJoint(id);
            Serial.printf(">> Cero establecido para M%d\n", id + 1);
        }
    }

    // ==========================================
    // COMANDOS MANUALES DE MOTORES (M1..M5)
    // ==========================================
    else if (cmd.startsWith("T") && cmd.indexOf(',') > 0) {
        int id       = cmd.charAt(1) - '1';
        char dir     = cmd.charAt(2);
        int commaIdx = cmd.indexOf(',');
        if (id >= 0 && id < _sistema->getNumMotors() && (dir == 'H' || dir == 'A')) {
            float pwm = cmd.substring(3, commaIdx).toFloat();
            int ms    = cmd.substring(commaIdx + 1).toInt();
            _robotControl->movMPWMT(id, pwm, dir, ms);
            Serial.printf(">> Pulso M%d -> Dir:%c | PWM:%.1f%% | %d ms\n", id + 1, dir, pwm, ms);
        }
    }
    else if (cmd.length() >= 2 && cmd.charAt(0) >= '1' && cmd.charAt(0) <= '5') {
        int id    = cmd.charAt(0) - '1';
        char dir  = cmd.charAt(1);
        float pwm = (cmd.length() > 2) ? cmd.substring(2).toFloat() : 0.0f;
        if (dir == 'H' || dir == 'A' || dir == 'S') {
            _robotControl->movMPWM(id, pwm, dir);
            Serial.printf(">> Manual M%d -> Dir:%c | PWM:%.1f%%\n", id + 1, dir, pwm);
        }
    }

    // ==========================================
    // JOG CONTINUO POR VELOCIDAD (SILENCIOSO PARA CERO LATENCIA)
    // ==========================================
    else if (cmd.startsWith("JV ")) {
        float v1, v2, v3, v4;
        if (sscanf(cmd.c_str(), "JV %f %f %f %f", &v1, &v2, &v3, &v4) == 4) {
            _robotControl->setJogVelocity(v1, v2, v3, v4);
        }
    }

    // ==========================================
    // COMANDOS DE TRAYECTORIA (PID Y JACOBIANO)
    // ==========================================
    else if (cmd.startsWith("MLJ ")) {
        float x, y, z, v, phi;
        int n = sscanf(cmd.c_str(), "MLJ %f %f %f %f %f", &x, &y, &z, &v, &phi);
        if (n == 4) {
            _robotControl->movLJc(x, y, z, v);
            Serial.printf(">> MovLJc (J^T): X=%.1f Y=%.1f Z=%.1f V=%.1f\n", x, y, z, v);
        } else if (n == 5) {
            _robotControl->movLJc(x, y, z, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovLJc (J^T Phi): X=%.1f Y=%.1f Z=%.1f V=%.1f Phi=%.1f\n", x, y, z, v, phi);
        }
    }
    else if (cmd.startsWith("ML ")) {
        float x, y, z, v, phi;
        int n = sscanf(cmd.c_str(), "ML %f %f %f %f %f", &x, &y, &z, &v, &phi);
        if (n == 4) {
            bool ok = _robotControl->movL(x, y, z, v);
            Serial.printf(">> MovL (IK+PID): %s\n", ok ? "OK" : "FUERA DE RANGO");
        } else if (n == 5) {
            bool ok = _robotControl->movL(x, y, z, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovL (IK+PID Phi): %s\n", ok ? "OK" : "FUERA DE RANGO");
        }
    }
    else if (cmd.startsWith("MJ ")) {
        float x, y, z, v, phi;
        int n = sscanf(cmd.c_str(), "MJ %f %f %f %f %f", &x, &y, &z, &v, &phi);
        if (n == 4) {
            bool ok = _robotControl->movJ(x, y, z, v);
            Serial.printf(">> MovJ (PID): %s\n", ok ? "OK" : "FUERA DE RANGO");
        } else if (n == 5) {
            bool ok = _robotControl->movJ(x, y, z, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovJ (PID Phi): %s\n", ok ? "OK" : "FUERA DE RANGO");
        }
    }
    else if (cmd.startsWith("MC ")) {
        float x1, y1, z1, x2, y2, z2, v, phi;
        int n = sscanf(cmd.c_str(), "MC %f %f %f %f %f %f %f %f", &x1, &y1, &z1, &x2, &y2, &z2, &v, &phi);
        if (n == 7) {
            bool ok = _robotControl->movC(x1, y1, z1, x2, y2, z2, v);
            Serial.printf(">> MovC (IK+PID): %s\n", ok ? "OK" : "ERROR");
        } else if (n == 8) {
            bool ok = _robotControl->movC(x1, y1, z1, x2, y2, z2, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovC (IK+PID Phi): %s\n", ok ? "OK" : "ERROR");
        }
    }
    else if (cmd.startsWith("MCJ ")) {
        float x1, y1, z1, x2, y2, z2, v, phi;
        int n = sscanf(cmd.c_str(), "MCJ %f %f %f %f %f %f %f %f", &x1, &y1, &z1, &x2, &y2, &z2, &v, &phi);
        if (n == 7) {
            bool ok = _robotControl->movCJc(x1, y1, z1, x2, y2, z2, v);
            Serial.printf(">> MovCJc (J^T): %s\n", ok ? "OK" : "ERROR");
        } else if (n == 8) {
            bool ok = _robotControl->movCJc(x1, y1, z1, x2, y2, z2, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovCJc (J^T Phi): %s\n", ok ? "OK" : "ERROR");
        }
    }
    else if (cmd.startsWith("MA ")) {
        float q1, q2, q3, q4, v;
        if (sscanf(cmd.c_str(), "MA %f %f %f %f %f", &q1, &q2, &q3, &q4, &v) == 5) {
            constexpr float D2R = static_cast<float>(PI) / 180.0f;
            bool ok = _robotControl->movA(q1 * D2R, q2 * D2R, q3 * D2R, q4 * D2R, v);
            Serial.printf(">> MovA (PID): %s\n", ok ? "OK" : "LIMITE EXCEDIDO");
        }
    }
    else if (cmd.startsWith("MZJ ")) {
        float z, v, phi;
        if (sscanf(cmd.c_str(), "MZJ %f %f %f", &z, &v, &phi) == 3) {
            _robotControl->movZJc(z, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovZJc (J^T): Z=%.1f V=%.1f Phi=%.1f\n", z, v, phi);
        }
    }
    else if (cmd.startsWith("MZ ")) {
        float z, v, phi;
        if (sscanf(cmd.c_str(), "MZ %f %f %f", &z, &v, &phi) == 3) {
            bool ok = _robotControl->movZ(z, v, phi * static_cast<float>(PI) / 180.0f);
            Serial.printf(">> MovZ (IK+PID): %s\n", ok ? "OK" : "FUERA DE RANGO");
        }
    }
    else if (cmd.startsWith("HZ") || cmd.startsWith("HOMZ")) {
        float v = 30.0f;
        int sp  = cmd.indexOf(' ');
        if (sp > 0) v = cmd.substring(sp + 1).toFloat();
        if (v <= 0.0f) v = 30.0f;
        _robotControl->homZ(v);
        Serial.printf(">> HomZ ejecutado (Vel=%.1f deg/s)\n", v);
    }
    else if (cmd == "H" || cmd.startsWith("H ") || cmd == "HOM" || cmd.startsWith("HOM ")) {
        float v = 30.0f;
        int sp  = cmd.indexOf(' ');
        if (sp > 0) v = cmd.substring(sp + 1).toFloat();
        if (v <= 0.0f) v = 30.0f;
        _robotControl->hom(v);
        Serial.printf(">> Hom ejecutado (Vel=%.1f deg/s)\n", v);
    }

    // ==========================================
    // SINTONIZACIÓN, GANANCIAS Y DATALOGGER
    // ==========================================
    else if (cmd == "TUNE") {
        telemetriaActiva = false;
        Serial.println(F("\n[!] AUTO-TUNE INICIADO (Telemetria pausada)"));
        _robotControl->startAutoTune();
    }
    else if (cmd.startsWith("SETGAIN ")) {
        int id;
        float kp, ki, fup, fdown;
        if (sscanf(cmd.c_str(), "SETGAIN %d %f %f %f %f", &id, &kp, &ki, &fup, &fdown) == 5 && id >= 1 && id <= 4) {
            _robotControl->setGains(id - 1, kp, ki, fup, fdown);
            Serial.printf(">> Ganancias M%d guardadas.\n", id);
        } else {
            Serial.println(F("[-] Uso: SETGAIN <1..4> <Kp> <Ki> <F_up_Nm> <F_dn_Nm>"));
        }
    }
    else if (cmd == "GETGAINS") {
        _robotControl->printGains();
    }
    else if (cmd.startsWith("LOG ")) {
        int tipo;
        unsigned long tiempo;
        if (sscanf(cmd.c_str(), "LOG %d %lu", &tipo, &tiempo) == 2 && tipo >= 1 && tipo <= 3) {
            modoLogActivo     = tipo;
            duracionLog       = tiempo;
            inicioLog         = millis();
            ultimoMuestreoLog = inicioLog;
            telemetriaActiva  = false;
            Serial.println(F("\n--- INICIANDO DATALOGGER ---"));
            if (tipo == 1)      Serial.println(F("Tiempo(ms),Q1(deg),Q2(deg),Q3(deg),Q4(deg)"));
            else if (tipo == 2) Serial.println(F("Tiempo(ms),V1(rad_s),V2(rad_s),V3(rad_s),V4(rad_s)"));
            else                Serial.println(F("Tiempo(ms),I1(A),I2(A),I3(A),I4(A)"));
        } else {
            Serial.println(F("[-] Uso: LOG <1=Ang, 2=Vel, 3=Corr> <tiempo_ms>"));
        }
    }
    else {
        Serial.println(F("[-] Comando no reconocido."));
    }
}

void MenuManager::ejecutarLogDinamico() {
    if (modoLogActivo == 0) return;

    unsigned long t_actual       = millis();
    unsigned long t_transcurrido = t_actual - inicioLog;

    if (t_actual - ultimoMuestreoLog >= 10) {
        ultimoMuestreoLog = t_actual;
        if (modoLogActivo == 1) {
            Serial.printf("%lu,%.2f,%.2f,%.2f,%.2f\n", t_transcurrido,
                          sensor_q[0] * 180.0f / static_cast<float>(PI),
                          sensor_q[1] * 180.0f / static_cast<float>(PI),
                          sensor_q[2] * 180.0f / static_cast<float>(PI),
                          sensor_q[3] * 180.0f / static_cast<float>(PI));
        } else if (modoLogActivo == 2) {
            Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f\n", t_transcurrido,
                          sensor_q_dot[0], sensor_q_dot[1], sensor_q_dot[2], sensor_q_dot[3]);
        } else if (modoLogActivo == 3) {
            Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f\n", t_transcurrido,
                          sensor_i_meas[0], sensor_i_meas[1], sensor_i_meas[2], sensor_i_meas[3]);
        }
    }

    if (t_transcurrido >= duracionLog) {
        modoLogActivo    = 0;
        telemetriaActiva = true;
        Serial.println(F("--- FIN DEL REGISTRO ---"));
    }
}

void MenuManager::run() {
    revisarColisiones();
    procesarComandosSeriales();
    if (modoLogActivo == 0) imprimirTelemetria();
    ejecutarLogDinamico();
}