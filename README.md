# Brazo Robótico Clasificador MR4GDL — Sistemas Embebidos (UNAL)

**Autores:** José Luis Pulido Fonseca · Helsin Irvin Ttito

**Institución:** Universidad Nacional de Colombia (UNAL)

**Asignatura:** Sistemas Embebidos

Sistema embebido autónomo de clasificación de piezas mecánicas (**tuercas, tornillos y arandelas**) implementado sobre un manipulador robótico articulado de 4 grados de libertad (más efector final electromagnético o pinza motorizada), gobernado por una tarjeta electrónica personalizada basada en **ESP32-P4 + ESP32-C6**, adquisición óptica inalámbrica mediante **ESP32-S3-CAM / ESP32-CAM** y un nodo de red, telemetría y proyección a ROS 2 sobre **Raspberry Pi 5**.

---

## Videos de Demostración (Google Drive)

| Demostración | Enlace a Google Drive | Contenido Mostrado |
| --- | --- | --- |
| **1. Red Neuronal Embebida (TinyML INT8)** | `[Ver Video 1 — Red Neuronal en Vivo (Google Drive)](https://drive.google.com/file/d/16aaXkN9mwx9jtySgq7pf3mHcFK7zt6JY/view?usp=sharing)` | Captura inalámbrica desde la cámara (`10.42.0.50/capture`), monitor web embebido en el ESP32-P4 (`http://<IP_P4>/`), inferencia en tiempo real de las 4 clases (`1_tuerca`, `2_tornillo`, `3_arandela`, `4_fondo`), latencia en milisegundos y validación por consenso de 3 cuadros consecutivos. |
| **2. Funcionamiento General del Sistema** | `[Ver Video 2 — Funcionamiento General MR4GDL (Google Drive)](PEGAR_ENLACE_DRIVE_FUNCIONAMIENTO_GENERAL)` | Encendido de la PCB personalizada (`Tarjeta_de_Control_MR4gdl`), inicialización SPI de los 5 drivers `DRV8873S`, calibración automática de corriente (`IPROPI`), enlace Wi-Fi al Access Point `raspi` en la Raspberry Pi 5, movimiento controlado de los ejes con encoders y accionamiento del efector final. |

---

## Resumen Ejecutivo y Alineación con Sistemas Embebidos

El proyecto integra en una única plataforma física las tres capas fundamentales de un sistema embebido moderno: diseño de **hardware a medida sobre MCU** (sin depender de placas de desarrollo con puertos abiertos), **inteligencia artificial embebida (TinyML)** entrenada con un *dataset* propio ejecutándose en el borde, y **comunicación inalámbrica cliente-servidor** con un nodo **MPU Linux embebido (Raspberry Pi 5)**.

A lo largo del desarrollo se migró desde un prototipo cableado previo basado en ESP32-S3 con módulos comerciales dispersos (puentes H `BTS7960`, ADC externo `ADS1115`, expansor `PCF8574` y relés en gabinete) hacia una **PCB integrada personalizada** centrada en el **ESP32-P4**, reduciendo drásticamente el cableado, integrando diagnóstico digital por SPI, sensado de corriente por hardware, protecciones eléctricas y ejecución concurrente en tiempo real bajo **FreeRTOS dual-core**.

### Estructura del Repositorio

* **`01_miniproyecto1_mcu_ml/`** — Diseño completo de hardware y PCB en KiCad (`Tarjeta_de_Control_MR4gdl`), librerías locales de símbolos/huellas/modelos 3D, archivos Gerber de manufactura, pipeline de adquisición de *dataset* propio, entrenamiento y exportación del modelo TinyML cuantizado en INT8 (`model_fasteners_int8.tflite`, `model_dataset.h` y `model_dataset.cpp`).
* **`02_miniproyecto2_mpu_control/`** — Configuración de la Raspberry Pi 5 como Access Point dedicado (`raspi` en `10.42.0.1`), firmware del servidor HTTP de captura en la cámara inalámbrica (`10.42.0.50`) y versión modular de compilación rápida en ESP32-P4 para validación de drivers, telemetría TCP (puerto `8888`) e inferencia RNA en vivo.
* **`03_proyecto_final_integrado/`** — Integración final del firmware dual-core en ESP32-P4 (`Core 1` para control en cascada y seguridad a `500 Hz` + `Core 0` para visión TinyML INT8 y servidor web) junto con el espacio de trabajo de proyección a **ROS 2** (`strelet_w4_description` y `strelet_w4_control`) y el puente inalámbrico UDP (`WifiBridge`).
* **`docs/`** — Esquemáticos en PDF, planos mecánicos, bitácora de depuración, parámetros de manufactura y enlaces a evidencias audiovisuales.



---

## Paso 1: Plataforma Mecánica y Selección de Actuadores (Contexto Físico)

El sistema embebido opera sobre una plataforma robótica articulada de 4 grados de libertad (evolución estructural de la arquitectura *Axum I / MR4GDL*), fabricada mediante impresión 3D en PLA (secciones paramétricas con relleno cúbico del 30 % y paredes perimetrales reforzadas en las zonas de alta concentración de esfuerzos) tras una iteración inicial de prueba de concepto en MDF.

### Criterios Mecánicos Clave que Condicionaron la Electrónica

* **Actuadores tipo tornillo sin fin (*Worm Gear*) con autobloqueo:** Se seleccionaron motorreductores DC de 12 V con caja sin fin por su capacidad de retener postura sin consumo elevado y su alta relación de reducción mecánica: cuatro unidades **JGY370** (6 RPM, caja `1000:1`, encoder Hall en cuadratura `44,000 PPR` efectivos en firmware: $11 \times 4 \times 1000$) para base, codo, muñeca y pinza, y una unidad **5840-31ZY** (7 RPM, caja `1154:1`, encoder Hall `23,080 PPR` efectivos: $5 \times 4 \times 1154$) para el hombro, donde el análisis estático-dinámico con carga útil de `200 g` exige mayor par (factor de seguridad $\ge 1.5$ en postura completamente extendida).
* **Soporte axial de la base (*Lazy Susan*):** En las pruebas iniciales en MDF y en el primer diseño de base se observó deflexión en la brida *D-Shaft* cuando el efector se alejaba del origen; se desacopló la carga axial del eje del motor mediante un rodamiento giratorio *Lazy Susan*, dejando al motor `M1` encargado exclusivamente del par de rotación.
* **Efectores finales intercambiables:** La muñeca integra una brida estándar (agujeros M3 a 16 mm) que admite herramientas modulares según la tarea: **electroimán de 12 V** (`300 mA`, `4.9 N` de sujeción, versiones horizontal a `0°` y vertical a `-90°`) para piezas ferromagnéticas como tuercas, tornillos y arandelas; **pinza paralela (*gripper*)** motorizada (`70 mm` de apertura, `M5`) con sensado de corriente para detectar agarre; y **punta rígida de calibración** (`24 mm`) para ajuste de *homing*.
* **Separación física de cableado:** Los arneses del brazo separan físicamente las líneas de potencia PWM de los motores respecto a los pares trenzados de alimentación (`5 V`/`GND`) y señales (`A`/`B`) de los encoders para minimizar el acoplamiento de ruido electromagnético.



### Ficha Técnica Resumida de la Plataforma Física

| Parámetro | Especificación | Detalle Técnico |
| --- | --- | --- |
| **Grados de libertad** | 4 GDL + Efector final (5.º eje / Electroimán) | Configuración antropomórfica (Base Z, Hombro Y, Codo Y, Muñeca Y) |
| **Alcance radial máximo / Peso** | `~630 mm` / `1.4 kg` | Eslabones $L_1=132\text{ mm}$, $L_2=304.3\text{ mm}$, $L_3=218\text{ mm}$, $L_4=103\text{ mm}$ |
| **Carga útil operativa** | `150–200 g` | Validada en postura horizontal extendida |
| **Alimentación de potencia** | `12 V DC` | Etapa de motores, electroimán y regulador buck |
| **Alimentación lógica** | `5 V` / `3.3 V` / `1.8 V` | Encoders en `5 V`; MCU/SPI en `3.3 V`; banco encoders MCU en `1.8 V`

 |

---

## Paso 2: Diseño de Hardware y Tarjeta PCB Personalizada en KiCad

El eje central del proyecto en la asignatura es el diseño, verificación y manufactura de la placa **`Tarjeta_de_Control_MR4gdl`**, desarrollada en **KiCad (v6+)** con biblioteca local autocontenida de símbolos (`.kicad_sym`), huellas (`.pretty/.kicad_mod`) y modelos 3D (`.step`).

### Evolución de la Arquitectura Electrónica

En el prototipo original del brazo se empleaba un ESP32-S3 conectado mediante cables sueltos a puentes H `BTS7960`, un convertidor ADC `ADS1115` por I2C, un expansor `PCF8574` y módulos de relés dentro de una caja de control. Para la tarjeta personalizada se reemplazó todo ese montaje por un diseño monolítico basado en **ESP32-P4** y cinco drivers inteligentes **DRV8873SPWPR**, eliminando módulos externos, reduciendo el volumen y sumando aceleración para redes neuronales y diagnóstico por bus SPI.

### Lista Completa de Componentes (BOM)

| Subsistema | Componente | Cant. | Especificación y Rol en la Tarjeta |
| --- | --- | --- | --- |
| **Procesador Principal** | Módulo Waveshare **ESP32-P4** (+ coprocesador **ESP32-C6**) | 1 | Dual-core RISC-V a `400 MHz`, `32 MB` PSRAM, `16 MB` Flash, extensiones vectoriales **PIE** para IA, periféricos ISP/PPA, 4 unidades PCNT, 2 grupos MCPWM y conectividad Wi-Fi/BLE vía ESP32-C6 (`esp_hosted`) |
| **Drivers de Motores** | **DRV8873SPWPR** (encapsulado `HTSSOP-24` con pad térmico) | 5 | Puente H integrado (`4.5–38 V`, hasta `10 A` pico), interfaz SPI de diagnóstico y configuración, control por `IN1`/`IN2` (`PH/EN` o `PWM`), salida de falla *open-drain* `nFAULT` y espejo de corriente proporcional `IPROPI` ($K_{\text{IPROPI}} = 1100$) |
| **Conversión de Nivel** | **TXB0108PW** (`U8` / `U10` y `U11`) | 2 | Traductores bidireccionales de 8 canales que adaptan las 10 señales de encoders de `5 V` (`VCCB`) al dominio lógico de `1.8 V` (`VCCA`) de los pines `GPIO39–GPIO48` del ESP32-P4 |
| **Regulación de Energía** | **LM2596-5** (`U1`) + **AMS1117-3.3** (`U2`) | 1 c/u | Etapa buck de `12 V → 5 V` (inductor `L1` de `33 µH`, diodo Schottky de reciclo y diodos Schottky `D1`/`D2` para conmutación segura entre alimentación externa `5V` y `VBUS` USB) + LDO de `5 V → 3.3 V` para lógica digital |
| **Conmutación Electroimán** | MOSFET N-Channel **AO3400A** (`Q1`) | 1 | Driver de bajo lado para bobina de `12 V` con resistencia en serie de compuerta de `330 Ω` (`R1`), resistencia *pull-down* de `10 kΩ` a GND y diodo Schottky *flyback* (`D7`) en antiparalelo con la carga |
| **Seguridad y Protección** | Supresor ESD **SRV05-4** + Bornera `Emergency_Stop` (`Conn_01x02`) | 1 c/u | Protección contra descargas electrostáticas en líneas `USB_DP`/`USB_DM`, LED indicador con resistencia de `330 Ω`, pulsadores de `BOOT` y `EN` (`10 kΩ` pull-up), y corte físico en la red `Disable` con botón hongo Normalmente Cerrado (`NC`) y pull-up `R21 = 2 kΩ` a `3.3 V` |
| **Interfaz Óptica Nativa** | Conector **FFC/FPC ZIF SMD 24 pines** (paso `0.5 mm`) | 1 | Puerto MIPI-CSI de 2 carriles (`CSI_DATA0/1`, `CSI_CLK`) y bus I2C/SCCB (`GPIO51`/`GPIO52` con pull-ups de `4.7 kΩ`) previsto en PCB para sensores tipo **OV5640** versión MIPI-CSI2

 |

### Ingeniería de Bloques Eléctricos y Decisiones de Diseño

* **Topología de los 5 drivers `DRV8873SPWPR`:**
* Se optó por la variante **SPI (`S`)** frente a la variante hardware (`H`) para leer registros internos de diagnóstico (`FAULT` `0x00`, `DIAG` `0x01`), configurar registros de control (`IC1_CON` `0x02`, `IC3_CON` `0x04`) y habilitar reposo individual por software, manteniendo al mismo tiempo control PWM directo de alta velocidad en `IN1`/`IN2` (ya que el DRV8873S no conmuta los puentes H por SPI).
* Los cinco drivers comparten `SCLK`, `SDI (MOSI)` y `SDO (MISO)` a `500 kHz` (`SPI_MODE1`), con un pin `nSCS` (*Chip Select*) exclusivo por cada chip para evitar colisiones en el bus.
* **Bomba de carga y desacople:** Cada driver implementa el circuito de referencia de Texas Instruments: capacitor cerámico de `47 nF` entre `CPL`–`CPH`, capacitor de `1 µF` en `VCP`, capacitor de `1 µF` en `DVDD` para estabilidad del núcleo digital, y desacople local en `VM` (`12 V`) compuesto por un cerámico rápido de `0.1 µF` en paralelo con un electrolítico de `100–470 µF` para absorber picos de arranque.
* **Sensado de corriente bidireccional (`IPROPI`):** En cada driver se unieron los pines 11 (`IPROPI1`, corriente hacia adelante) y 12 (`IPROPI2`, corriente en reversa) a un único nodo con una resistencia sensora de **`1.5 kΩ`** a GND, enrutado a un solo canal ADC por motor. Con $K_{\text{IPROPI}} = 1100$ y $R_{\text{IPROPI}} = 1.5\text{ k}\Omega$, el voltaje sensado sigue $V_{\text{ADC}} = (I_{\text{motor}} / 1100) \cdot 1500$, dando un techo teórico de lectura de $I_{\max} \approx 2.42\text{ A}$ a `3.3 V`.
* **Agrupación de `nFAULT`, `nSLEEP` y `DISABLE`:** Las cinco salidas *open-drain* `nFAULT` se unieron en un único bus (`GPIO33`) con una resistencia *pull-up* de `10 kΩ` a `3.3 V` (al dispararse una falla, el firmware consulta `DIAG` por SPI para identificar el driver y causa exacta, incluida subtensión *UVLO* si los 12 V están apagados). Las cinco entradas `nSLEEP` convergen en `GPIO50` (aprovechando el *pull-down* interno del DRV8873 para mantener los motores dormidos durante el arranque del MCU). Finalmente, los cinco pines `DISABLE` (pin 9, activos en alto) comparten la red `Disable` conectada a GND a través de un pulsador de emergencia **Normalmente Cerrado (NC)** en bornera con *pull-up* de `2 kΩ` a `3.3 V`: al golpear el hongo de emergencia el circuito se abre, la línea sube a `3.3 V` y corta instantáneamente las 5 etapas de potencia por hardware sin depender del software.


* **Adaptación de niveles lógicos para encoders (`5 V ↔ 1.8 V`):** En el ESP32-P4, el bloque `GPIO39–GPIO48` opera en un dominio lógico de `1.8 V`, mientras los encoders Hall de los motores JGY370 y 31ZY se alimentan a `5 V` (cable azul a `5 V`, verde a `GND`, amarillo y blanco a señales). Se emplearon dos **TXB0108PW** (`VCCA = 1.8 V`, `VCCB = 5 V`) con sus capacitores de desacople locales, resistencia `OE` de `10 kΩ` en serie hacia `1.8 V` y canales sobrantes (`A3–A8` y `B3–B8` de `U11`) aterrizados a `GND` para suprimir ruido y oscilaciones.
* **Puertos USB duales y pines de *strapping*:** Se diferenciaron los dos controladores USB internos del ESP32-P4, enrutando el puerto de programación y consola (`USB-Serial/JTAG`) a los pines dedicados **48 (`USB_DM`)** y **49 (`USB_DP`)**, y dejando libres los pines **50/51 (`GPIO24`/`GPIO25`, USB 2.0 OTG)**; asimismo se evitaron los pines críticos de *strapping* (`GPIO0`, `GPIO37`, `GPIO38`) para cargas como el MOSFET del electroimán.



### Mapa Completo de Pines en la PCB (`BOARD_CFG` y `MOTOR_HW_CFG`)

**Señales Globales de Tarjeta:**

| Señal | GPIO (ESP32-P4) | Función y Configuración Eléctrica |
| --- | --- | --- |
| `SCLK` / `SDI (MOSI)` / `SDO (MISO)` | `6` / `7` / `8` | Bus SPI compartido de los 5 DRV8873S (`500 kHz`, `SPI_MODE1`) |
| `PWDN` | `9` | Control de apagado auxiliar / cámara |
| `nFAULT` | `33` | Bus global *open-drain* de fallas DRV8873S (`10 kΩ` pull-up a `3.3 V`) |
| `nSLEEP` | `50` | Habilitación / reposo global de los 5 drivers (activo en alto) |
| `SDA` / `SCL` | `51` / `52` | Bus I2C/SCCB con resistencias pull-up de `4.7 kΩ` a `3.3 V` |
| `pinIman` | `53` | Compuerta del MOSFET `AO3400A` (`330 Ω` serie + `10 kΩ` pull-down) |
| `pinLed` | `54` | LED indicador de estado / activación (`330 Ω` limitadora) |
| `USB_DM` / `USB_DP` | Pines `48` / `49` | Programación y Monitor Serial nativo USB-CDC (`921600` baud)

 |

**Asignación de Canales por Eje (5 Motores):**

| Motor / Eje | Modelo y Resolución (`PPR`) | `nSCS` | `IN1` | `IN2` | `ADC` (`IPROPI`) | `EncA` / `EncB` (`1.8 V`) | Periféricos Hardware |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **M1 (Base)** | JGY370 (`44,000`) | `28` | `27` | `26` | `23` (`ADC1`) | `39` / `40` | MCPWM Grupo 0 (`20 kHz`) + PCNT |
| **M2 (Hombro)** | 5840-31ZY (`23,080`) | `31` | `30` | `29` | `49` (`ADC2`) | `41` / `42` | MCPWM Grupo 0 (`20 kHz`) + PCNT |
| **M3 (Codo)** | JGY370 (`44,000`) | `2` | `13` | `32` | `22` (`ADC1`) | `43` / `44` | MCPWM Grupo 1 (`20 kHz`) + PCNT |
| **M4 (Muñeca)** | JGY370 (`44,000`) | `10` | `11` | `12` | `21` (`ADC1`) | `45` / `46` | MCPWM Grupo 1 (`20 kHz`) + PCNT |
| **M5 (Gripper)** | JGY370 (`44,000`) | `5` | `4` | `3` | `20` (`ADC1`) | `47` / `48` | MCPWM Grupo 1 (`20 kHz`) + ISR IRAM

 |

### Bitácora de Revisión y Correcciones Críticas en el Esquemático

Previo a la generación de los archivos Gerber se realizaron auditorías bloque por bloque del esquemático en KiCad, corrigiendo errores que habrían inutilizado la primera fabricación:

1. **Etapa Buck `LM2596-5` y LDO `AMS1117-3.3`:** Se corrigió el trazado del pin `OUT` para pasar obligatoriamente por el inductor `L1` antes del nodo `5vR` y del retorno de realimentación `FB`, y se reorientaron los capacitores de filtrado (`C3`, `C4`, `C5`, `C7`) del AMS1117 para eliminar cortocircuitos en la red de alimentación.
2. **Arranque del ESP32-P4 (`EN` y `BOOT`):** Se agregó la resistencia *pull-up* de `10 kΩ` (`R4`) a `3.3 V` en el botón `EN` y se verificó `R5` (`10 kΩ`) sobre `GPIO36/BOOT_EN` manteniendo limpio `GPIO35/BOOT`.
3. **Conversores `TXB0108PW` (`U8`/`U10` y `U11`):** Se corrigió la tensión `VCCB` (pin 19) de `3.3 V` a **`5 V`** para igualar la lógica de los encoders, se movieron las resistencias `OE` (`R16`/`R25` de `10 kΩ`) a conexión en serie hacia `1.8 V` (eliminando la fuga directa a tierra) y se conectaron a `GND` todos los canales no utilizados de `U11`.
4. **Sensado bidireccional `IPROPI1` + `IPROPI2`:** Inicialmente solo `IPROPI1` iba al ADC; se unieron los pines 11 y 12 de los 5 drivers sobre una única resistencia de `1.5 kΩ` hacia GND para medir par y colisiones en ambos sentidos de giro.
5. **Chip Select independientes (`nSCS1`–`nSCS5`):** Se reemplazó un `nSCS` común por 5 líneas dedicadas para habilitar lectura de registros SPI sin colisión en `SDO`.
6. **Lógica de parada de emergencia (`DISABLE`):** Se corrigió el interruptor de Normalmente Abierto (`NO`) a bornera para botón **Normalmente Cerrado (`NC`)** con una sola red unificada `Disable` y *pull-up* de `2 kΩ` a `3.3 V`, evitando que los drivers arrancaran permanentemente deshabilitados.
7. **MOSFET de electroimán y Bus I2C:** Se incorporó la resistencia *pull-down* de `10 kΩ` en la compuerta del `AO3400A` (evitando disparos espurios en el arranque), se validó la polaridad del diodo Schottky *flyback* (`D7`, cátodo a `12 V` y ánodo al drenador) y se agregaron *pull-ups* de `4.7 kΩ` en `SDA`/`SCL`.
8. **USB y par diferencial MIPI-CSI:** Se trasladaron las líneas `D-`/`D+` a los pines 48 y 49 del ESP32-P4 y se corrigió la etiqueta duplicada `CSI_CLKN` en los pines 17 y 18 del conector de cámara a `CSI_CLKN` / `CSI_CLKP`.



### Especificaciones de Manufactura de la PCB (JLCPCB)

Para garantizar integridad térmica en los 5 puentes H y soldabilidad en el conector SMD de paso fino (`0.5 mm`), la placa se configuró con los siguientes parámetros de fabricación:

| Parámetro de Manufactura | Valor Seleccionado | Justificación Técnica |
| --- | --- | --- |
| **Formato / Cantidad** | `Single pieces` · `5 pcs` | Prototipo unitario de validación |
| **Material / Sustratos** | `FR-4` · `S1000H TG150` (`TG 150–160`) | Mayor resistencia térmica ante disipación de los 5 DRV8873S |
| **Grosor / Capas** | `1.6 mm` · `2` / `4 Layers` | Rigidez mecánica y planos de masa (`GND`) para retorno de potencia |
| **Reglas mínimas** | `6/6 mil` pista/espaciado · `0.3 mm` perforación | Compatible con reglas estándar de KiCad y vías térmicas |
| **Acabado superficial** | **`ENIG` (Immersion Gold)** *(alt. HASL lead free)* | Superficie completamente plana crítica para soldar el conector FFC de `0.5 mm` |
| **Proceso de vías / Cobre** | `Tenting vias` · `1 oz` (o `2 oz Cu` en potencia) | Protección contra puentes de estaño y manejo seguro de corrientes pico

 |

---

## Paso 3: Arquitectura de Red y Adquisición de Video Inalámbrica

### Decisión de Arquitectura Óptica (De MIPI-CSI a Nodo Cámara Wi-Fi)

Si bien la PCB contempla tanto el conector FFC/FPC de 24 pines para cámara **MIPI-CSI2** (OV5640) como el puerto **USB 2.0 OTG High-Speed** (capaz de admitir cámaras USB UVC a 480 Mbps), durante la integración mecánica y eléctrica se evidenciaron dos retos prácticos: el cable FFC adquirido de 24 pines era de tipo *Reverse Direction* (invirtiendo la numeración de pines de extremo a extremo y exigiendo una variante estrictamente MIPI-CSI2 frente a las OV5640 DVP comerciales), y el movimiento continuo del manipulador somete a fatiga mecánica cualquier cable plano flexible además de exponerlo al ruido conmutado de los motores.

Por ello, para la fase operativa se desacopló la adquisición visual mediante un **nodo de cámara Wi-Fi independiente** (probado tanto en **ESP32-S3 N16R8 con sensor OV3660 y OPI PSRAM** como en **ESP32-CAM AI-Thinker con sensor OV2640**), comunicado a través de una red local dedicada gestionada por la **Raspberry Pi 5**.

### Topología de Red Dedicada (Hotspot `raspi` en 2.4 GHz)

La **Raspberry Pi 5** actúa como Access Point (`raspi`, subred `10.42.0.0/24`) en banda `2.4 GHz` con seguridad **WPA2-Personal**, aislando el tráfico de visión y telemetría de redes universitarias congestionadas. Tanto la cámara como el ESP32-P4 desactivan el ahorro de energía Wi-Fi (`WiFi.setSleep(false)` y `esp_wifi_set_ps(WIFI_PS_NONE)`) para eliminar latencias periódicas de `200–300 ms`.

| Dispositivo | Rol en la Arquitectura | Dirección IP | Endpoints / Interfaces |
| --- | --- | --- | --- |
| **Raspberry Pi 5 (MPU)** | Access Point Wi-Fi (`raspi`), terminal de operación remota y futuro nodo maestro ROS 2 | `10.42.0.1` | Enrutamiento 2.4 GHz · Consola TCP (`nc <IP_P4> 8888`) · Acceso web de monitoreo |
| **ESP32-S3-CAM / ESP32-CAM** | Nodo de captura óptica (`OV3660` / `OV2640`, VGA `640×480` JPEG en PSRAM) | `10.42.0.50` | `GET [http://10.42.0.50/capture](http://10.42.0.50/capture)` (entrega con `Content-Length`) · `/stream` (solo encuadre/enfoque) |
| **ESP32-P4 (`+ ESP32-C6`)** | Controlador en tiempo real + Inferencia TinyML INT8 + Servidor HTTP/TCP | DHCP (`10.42.0.x`) | Monitor RNA Web: `http://<IP>/` y JSON `http://<IP>/rna` (puerto `80`)<br>

<br>Espejo Serial-WiFi TCP: puerto `8888`<br>

<br>Monitor Serial USB-CDC: `921600` baud

 |

### Depuración de Conectividad e Integridad de Fotogramas

Durante las pruebas en laboratorio se implementaron mecanismos específicos de diagnóstico y resiliencia de red:

* **Control de contención `/stream` vs `/capture`:** Al utilizar un servidor HTTP de un solo cliente en la cámara, mantener abierto `/stream` en un navegador bloquea las solicitudes `/capture` del ESP32-P4; por ello `/stream` se reserva para calibrar encuadre/iluminación y se cierra durante la operación autónoma.
* **Validación estricta de tramas JPEG y códigos de diagnóstico:** El cliente HTTP del ESP32-P4 (`descargarJpegHTTP()`) valida código `200 OK`, tamaño acotado (`201 B` a `120 KB`) y marcadores binarios `0xFF 0xD8` (inicio) y `0xFF 0xD9` (fin), reportando códigos específicos ante anomalías (`cod:-1` cámara inalcanzable, `cod:-12` respuesta sin `Content-Length`, `cod:-13` JPEG mayor a `120 KB`, `cod:-15` fotograma corrupto o truncado).
* **Saneamiento de credenciales Wi-Fi:** Durante las pruebas con ESP32-CAM (OV2640, `PID: 0x26`) se diagnosticó y corrigió un fallo de asociación (`status=6 / WL_DISCONNECTED`) causado por un espacio invisible al final del SSID y requisitos de seguridad `WPA2-Personal` (evitando `WPA3`).



---

## Paso 4: Red Neuronal Embebida (TinyML INT8 en ESP32-P4)

El módulo de inteligencia artificial se entrenó con un **dataset propio** capturado directamente sobre el área de inspección del manipulador, cuantizado completamente a enteros de 8 bits (**INT8**) para reducir memoria y acelerar la aritmética en el microcontrolador, y desplegado en el **ESP32-P4** sobre **TensorFlow Lite Micro** (`Chirale_TensorFlowLite`).

### Especificaciones del Modelo y Gestión de Memoria (PSRAM)

* **Clases de clasificación (4):**
1. `0: 1_tuerca`
2. `1: 2_tornillo`
3. `2: 3_arandela`
4. `3: 4_fondo` *(estado de reposo / mesa vacía)*


* **Arquitectura y artefacto desplegado:** Tensor de entrada **`128 × 128 × 3`** (`int8`), formato FlatBuffer TFLite v3 (`model_fasteners_int8_tflite`) exportado con TensorFlow `2.21.0`, tamaño de **`~1 MB`** en memoria Flash (`~5.7 MB` como arreglo fuente C++), alineado en memoria a 16 bytes (`alignas(16)`).
* **Distribución dinámica en los `32 MB` de PSRAM del ESP32-P4:**
* `jpegBuffer`: **`120 KB`** para recepción de fotogramas HTTP sin truncamiento.
* `rgb888Buffer`: **`921.6 KB`** (`640 × 480 × 3` bytes) para descompresión completa de la escena.
* `tensorArena`: **`600 KB`** (alineados a 16 bytes) destinados al `MicroInterpreter` (`AllOpsResolver`) y activaciones intermedias de la red.





### Pipeline de Visión e Inferencia Paso a Paso (`Core 0`)

1. **Adquisición HTTP (`descargarJpegHTTP`):** Solicita un fotograma VGA (`640×480`) a `[http://10.42.0.50/capture](http://10.42.0.50/capture)` con reutilización de conexión (`http.setReuse(true)`) y verificación de integridad `FFD8...FFD9`.
2. **Decodificación JPEG → RGB888 (`TJpg_Decoder`):** Decodifica el JPEG por bloques en formato RGB565 y mediante `tjpgOutputCallback()` expande cada píxel a 24 bits (RGB888) en `rgb888Buffer`.
3. **Recorte de Región de Interés (ROI) y remuestreo (`preprocesarFrameINT8`):** Extrae el **80 % central** de la imagen (`512 × 384 px` a partir de `(64, 48)`) para descartar bordes del entorno y reduce la imagen a `128 × 128` mediante promediado espacial por área (*area averaging*), reduciendo *aliasing* y ruido de cámara.
4. **Cuantización dinámica a INT8:** Convierte cada canal RGB promediado $x \in [0, 255]$ al dominio `int8` utilizando los parámetros `inScale` e `inZp` leídos dinámicamente del tensor de entrada en tiempo de arranque:

$$q = \operatorname{clamp}\!\left(\operatorname{round}\!\left(\frac{x}{\text{inScale}}\right) + \text{inZp},\,-128,\,127\right)$$


5. **Inferencia y descuantización de probabilidades:** Invoca `interpreter->Invoke()`, mide la latencia exacta de inferencia (`lastInfMs`) y descuantiza los 4 *logits* de salida a probabilidades:

$$p_i = (y_i - \text{outZp}) \cdot \text{outScale}$$


6. **Filtrado de robustez por confianza y consenso temporal:** Para evitar falsos disparos cuando una pieza entra o sale del encuadre, una detección solo se confirma si la probabilidad máxima supera **`CONFIDENCE_THRESH = 0.80` (80 %)** y la clase ganadora se repite de forma idéntica durante **`CONSENSUS_FRAMES = 3` cuadros consecutivos**. Una vez clasificada y despachada la pieza, el sistema bloquea re-disparos repetidos de esa misma clase hasta observar nuevamente `4_fondo`.



### Monitor Web Embebido y Optimización de Compilación

* **Interfaz de diagnóstico en tiempo real (`WebServer` puerto `80`):** El ESP32-P4 expone una página HTML interactiva en `http://<IP_P4>/` y un endpoint JSON con cabecera CORS en `http://<IP_P4>/rna` que publica en vivo `clase`, `conf`, `inf_ms`, `confirmado`, el vector `probs[4]` y el estado `brazo_ocupado`.
* **Separación de compilación (`model_dataset.h` + `model_dataset.cpp`):** Mantener el arreglo de `~5.7 MB` directamente en el archivo `.h` obligaba al compilador a reprocesarlo en cada cambio menor del firmware (demorando varios minutos). Al declararlo `extern` en `model_dataset.h` y trasladar los bytes a `model_dataset.cpp`, Arduino IDE compila el modelo en caché una sola vez y reduce las compilaciones posteriores a pocos segundos.



---

## Paso 5: Arquitectura de Firmware Dual-Core (FreeRTOS) y Subsistema de Control

### Distribución Determinista entre Núcleos del ESP32-P4

Para evitar que las latencias variables de red Wi-Fi, las peticiones HTTP o la inferencia neuronal degraden la lectura de encoders o el lazo de potencia, la ejecución se segrega estrictamente en los dos núcleos RISC-V de `400 MHz`:

* **Core 0 (`tareaVisionTinyML`, stack `16 KB`):** Administra la conexión Wi-Fi STA hacia `raspi` mediante el coprocesador ESP32-C6, atiende el servidor web de monitoreo RNA (`/` y `/rna`), descarga y decodifica fotogramas JPEG, ejecuta la inferencia TinyML INT8 y comunica las piezas confirmadas al Core 1 mediante una cola segura de FreeRTOS (`colaPiezasDetectadas`).
* **Core 1 (`loop()` principal):** Atiende el hardware de tiempo real (`SystemConfig`), el muestreo periódico de sensores a **`500 Hz`** (`SENSOR_PERIOD_US = 2000 µs`), la supervisión continua de seguridad (`nFAULT` y sobrecorriente), el almacenamiento en memoria no volátil (`NVS`), el puente de consola USB + TCP (`DualPrint` en puerto `8888`) y el subsistema de control del manipulador.



### Capa de Abstracción de Hardware (`SystemConfig`)

El módulo `SystemConfig` encapsula el manejo directo de los periféricos del ESP32-P4:

* **Generación PWM (`MCPWM` a `20 kHz`):** Reloj de `10 MHz` y periodo de `500 ticks` distribuidos en los dos grupos MCPWM (Grupo 0 para `M1–M2`, Grupo 1 para `M3–M5`), operando los puentes H en modulación **Slow Decay** para una respuesta más lineal y menor rizado de corriente.
* **Decodificación de encoders sin carga a la CPU (`PCNT` + `ISR`):** Los 4 ejes principales (`M1–M4`) utilizan las cuatro unidades hardware `PCNT` en cuadratura `×4` con acumulador extendido (`accum_count = true`), *watch points* en `±30000` (evitando desbordamiento en motores de `44,000 PPR`) y filtro anti-rebote digital de `1000 ns`. El 5.º motor (`M5`) utiliza una rutina de interrupción `IRAM_ATTR` con lectura directa `gpio_get_level()`.
* **Memoria No Volátil (`NVS`) orientada a eventos:** Las posiciones absolutas de los encoders y las ganancias calibradas se guardan en `Preferences` únicamente en reposo o ante parada de emergencia, preservando el marco de referencia tras cortes de energía sin desgastar la memoria Flash ni bloquear la caché durante el movimiento.



### Resumen del Subsistema de Control y Cinemática *(Soporte de Actuación)*

*(Dado que el foco principal de la asignatura es la arquitectura embebida, la PCB personalizada y la red neuronal en el borde, el controlador del brazo se integró como módulo de soporte heredado y adaptado desde la plataforma Axum I / MR4GDL)*:

* **Estimación de estado (Filtro de Kalman Discreto):** Para evitar el ruido amplificado de derivar numéricamente los pulsos de los encoders, cada articulación emplea un Filtro de Kalman Discreto (estado $x = [q, \dot{q}]^T$, modelo CWNA) junto con un filtro de Kalman 1D para suavizar la lectura analógica de corriente `IPROPI`.


* **Control en cascada multitasas:** Separa un lazo externo de trayectoria/posición (`100 Hz`, $\Delta t = 10\text{ ms}$) de un lazo interno rápido (`400–500 Hz`, $\Delta t = 2\text{–}2.5\text{ ms}$) que combina término predictivo *feedforward*, controlador PI con integración trapezoidal y *anti-windup*, compensación no lineal de gravedad y compensación de fricción asimétrica de **Stribeck** para vencer la resistencia estática de las cajas *worm* ($F_c + (F_s - F_c)e^{-(|\dot{q}_{\text{ref}}|/\omega_s)^2}$).


* **Cinemática Denavit-Hartenberg y perfiles suaves:** El módulo `Kinematic` resuelve cinemática directa (FK), cinemática inversa analítica (IK en 3-DOF con muñeca libre y 4-DOF con inclinación $\phi$ fija) y matrices Jacobianas con inversa amortiguada (**Damped Least Squares — DLS**, $\lambda^2 = 0.01$) para evitar singularidades. Las trayectorias (`MovA` articular, `MovJ` punto a punto, `MovL`/`MovLJc` lineales y `MovC`/`MovCJc` circulares) utilizan interpolación polinomial quíntica libre de tirones (*jerk-free*) y paredes virtuales de seguridad a `1.5°` de los límites físicos (`M1: ±175°`, `M2: -45° a 135°`, `M3: ±160°`, `M4: ±100°`).


* **Auto-sintonización y validación previa:** El firmware incluye una rutina `AutoTune` que mapea automáticamente la fricción estática por rampa de PWM y sintoniza $K_p$/$K_i$ guardándolos en NVS. En pruebas experimentales previas de la plataforma, el controlador demostró convergencia angular sin sobreimpulso notable (limitada únicamente por el *backlash* mecánico de las cajas *worm*, entre `2°` y `5°` según el ajuste de bridas) y ejecutó rutinas completas de *pick-and-place* con el electroimán vertical.



### Consola de Comandos y Telemetría (USB `921600` baud y Wi-Fi TCP `8888`)

La consola de depuración está espejada simultáneamente por el puerto USB-CDC y por un servidor TCP en el puerto **`8888`**, permitiendo operar y diagnosticar el robot de forma inalámbrica desde la Raspberry Pi 5 (`nc <IP_P4> 8888`):

| Comando | Categoría | Descripción |
| --- | --- | --- |
| `S` / `STOP` | Seguridad | Parada inmediata de los 5 motores (`PWM = 0`) y guardado en NVS |
| `DIAG` / `CLEAR` | Drivers SPI | Lee y muestra los registros de falla/diagnóstico SPI de los 5 DRV8873S y limpia fallas latcheadas |
| `SLEEP [1..5]` / `WAKE [1..5]` | Drivers SPI | Coloca en modo reposo o despierta todos los drivers o un eje específico |
| `D` / `CALI` | Sensado `IPROPI` | Imprime corrientes calibradas/crudas y recalibra los offsets en reposo de los 5 canales ADC |
| `IP` / `RNA` / `P` | Red y Visión | Muestra IP/RSSI, estado instantáneo de la RNA y pausa/reanuda telemetría periódica |
| `E1` / `E0` | Efector Final | Activa o desactiva el electroimán (`GPIO53` → MOSFET `AO3400A`) |
| `Z` / `Z<1..5>` | Encoders | Fija el cero relativo (*offset*) de todos los ejes o de un motor individual |
| `T<1..5><H|A><PWM>,<ms>` | Prueba Segura | Pulso temporizado no bloqueante (`5–2000 ms`, ej. `T1H35,300`) con frenado automático |
| `<1..5><H|A|S>[PWM]` | Manual PWM | Giro continuo horario (`H`), antihorario (`A`) o paro (`S`) en lazo abierto (incluye gripper `M5`) |
| `MA` / `H` / `HZ` / `JV` | Movimiento | Poses articulares en grados (`MA q1 q2 q3 q4 vel`), Home, Home cero y jog por velocidad |
| `LOG <1|2|3> <ms>` | Datalogger | Captura CSV a `100 Hz` (`1`: ángulos, `2`: velocidades, `3`: corrientes)

 |

---

## Paso 6: Depuración de Integración, Compilación y Proyección a ROS 2

### Hallazgos y Correcciones Clave Durante la Integración del Firmware

La auditoría de integración entre el código de visión (Core 0) y el controlador de tiempo real (Core 1) permitió detectar y corregir cuatro fallos críticos:

1. **Unidades en poses de clasificación:** Las poses destino (`POSE_ESPERA`, `POSE_TUERCA`, `POSE_TORNILLO`, `POSE_ARANDELA`) se declararon en grados mientras `ControlManager::movA()` valida contra límites en radianes; se identificó la conversión obligatoria `× (M_PI / 180.0f)` para evitar rechazos silenciosos de trayectoria.
2. **Detección real de fin de movimiento:** `CascadeControl()` retorna el estado de salud del lazo (no si está en movimiento); se requirió distinguir explícitamente `isIdle()` / `isMoving()` (`traj_space != 'S' || is_tuning`) para que la máquina de estados no expirara por `TIMEOUT_MOV_MS` (`12 s`).
3. **Vigilancia ininterrumpida de seguridad:** Se determinó que la lectura de colisiones por corriente, la bandera hardware `nFAULT` y el comando de parada `S`/`STOP` deben permanecer activos incluso cuando `brazoOcupado == true`.
4. **Seguridad IRAM y caché Flash:** Se reemplazó `digitalRead()` por `gpio_get_level()` dentro de la `ISR` de `M5` y se restringieron las escrituras a `NVS` exclusivamente a los instantes en reposo, eliminando el riesgo de *Guru Meditation Error (Cache disabled)* al coexistir Wi-Fi, Flash e interrupciones de encoder.
5. **Perfil ligero de validación rápida:** Para agilizar pruebas en banco de la PCB, drivers SPI, encoders, consola TCP y TinyML sin esperar compilaciones pesadas de librerías matriciales (`ArduinoEigenDense`), se estructuró una variante ligera de 5 archivos (`MainFinal.ino`, `SystemConfig.h/.cpp`, `model_dataset.h/.cpp`) compilable en pocos segundos.



### Configuración de Compilación en Arduino IDE

* **ESP32-P4 (Tarjeta personalizada `Tarjeta_de_Control_MR4gdl`):**
* **Board:** `ESP32P4 Dev Module`
* **Flash Size / Mode:** `16 MB` / `DIO`
* **Partition Scheme:** `Huge APP` *(indispensable para alojar TFLM + modelo INT8 de `~1 MB` + pila Wi-Fi)*
* **PSRAM:** `Enabled` *(obligatorio para `jpegBuffer`, `rgb888Buffer` y `tensorArena`)*
* **USB CDC On Boot:** `Enabled` · Monitor Serial a `921600` baud


* **ESP32-S3-CAM (`OV3660`) / ESP32-CAM (`OV2640`):**
* **ESP32-S3:** `ESP32S3 Dev Module`, `PSRAM: OPI PSRAM`, `USB CDC On Boot: Enabled`
* **ESP32-CAM:** `AI Thinker ESP32-CAM`, `Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)`, `Upload Speed: 115200`





### Secuencia de Puesta en Marcha y Verificación

1. **Encender la Raspberry Pi 5** y verificar el punto de acceso `raspi` (`10.42.0.1`) en `2.4 GHz`.
2. **Alimentar el nodo de cámara inalámbrica** y verificar desde navegador que `[http://10.42.0.50/capture](http://10.42.0.50/capture)` devuelva una imagen VGA (`640×480`) enfocada sobre la zona de clasificación (cerrar `/stream` tras el encuadre).
3. **Energizar la PCB con `12 V` y USB** (los `12 V` deben estar presentes para evitar alerta *UVLO* en `nFAULT`), esperar la calibración automática de `IPROPI` y confirmar en el Monitor Serial (`921600` baud) los mensajes `[RNA OK]` (arena usada e `inScale`/`inZp`) y `[WiFi P4 OK]` con la IP asignada.
4. **Supervisar y operar el sistema:** Abrir `http://<IP_P4>/` para visualizar la clasificación TinyML en tiempo real, y conectar desde la Raspberry Pi 5 mediante `nc <IP_P4> 8888` para leer telemetría, ejecutar `DIAG`, probar pulsos `T<id><dir><pwm>,<ms>` y accionar el electroimán (`E1`/`E0`).



### Escalabilidad: Integración Inalámbrica con ROS 2 en Raspberry Pi 5

Como fase de proyección dentro de la arquitectura cliente-servidor del curso, el firmware del ESP32-P4 y el entorno Linux de la Raspberry Pi 5 quedan estructurados para operar bajo **ROS 2** mediante dos paquetes (`strelet_w4_description` con URDF/mallas STL para visualización en **RViz2**, y `strelet_w4_control` con los nodos `wifi_bridge`, `ik_node`, `ik_cli` y `strelet_commander`). En este esquema, el módulo `WifiBridge` en el ESP32-P4 intercambia datagramas **UDP** de baja latencia (puerto `8888` para consignas `Q`, `JV`, `PING`, `CMD` con *watchdog* de seguridad de `2 s`, y puerto `8889` para telemetría de encoders y corrientes a `25 Hz`), delegando la planificación de alto nivel a la Raspberry Pi 5 mientras el ESP32-P4 mantiene el control determinista local y la seguridad eléctrica.

---

¿Quieres que te ajuste algún dato específico (por ejemplo, las métricas de exactitud o latencia promedio en milisegundos que obtuvieron en el video de la red neuronal) o prefieres que también te genere una versión en PDF lista para entregar?