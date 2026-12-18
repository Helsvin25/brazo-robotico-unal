#ifndef MENUMANAGER_H
#define MENUMANAGER_H

#include <Arduino.h>
#include "SystemConfig.h"
#include "ControlManager.h"

class MenuManager {
private:
    ControlManager* _robotControl;
    SystemConfig*   _sistema;

    float* sensor_q        = nullptr;
    float* sensor_q_dot    = nullptr;
    float* sensor_i_meas   = nullptr;
    float* sensor_v_fuente = nullptr;

    const float* limites_corriente;

    bool          telemetriaActiva        = true;
    unsigned long telemetryIntervalMs     = 500;
    unsigned long ultimaTelemetria        = 0;
    unsigned long ultimaRevisionColision  = 0;
    bool          faultReported           = false;

    int           modoLogActivo     = 0;
    unsigned long inicioLog         = 0;
    unsigned long ultimoMuestreoLog = 0;
    unsigned long duracionLog       = 0;

    char    _cmdBuf[96];
    uint8_t _cmdIdx = 0;

    void ejecutarComando(String cmd);

public:
    MenuManager(ControlManager* robotControl,
                SystemConfig* sistema,
                const float* limites,
                unsigned long telemetryMs = 500);

    void joinSensors(float* q, float* q_dot, float* i_meas, float* v_fuente = nullptr);
    void procesarComandosSeriales();
    void revisarColisiones();
    void imprimirTelemetria();
    void ejecutarLogDinamico();
    void run();
};

#endif
