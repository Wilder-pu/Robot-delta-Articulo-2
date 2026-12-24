/*
  ROBOT DELTA 3GDL — firmware para STM32F407 ("STM32F4VE" / Black F407VE) con Arduino IDE + STM32duino
  ---------------------------------------------------------------------------------------------------
  FIRMWARE 4 = firmware 3 (generador de pasos, homing, ENA, ventosa; protocolo G ? S ... igual) MAS:
    * ENCODERS (GHST58-6G2000BMP526, 2000 pulsos por canal) contados POR HARDWARE en modo x4 (8000 cuentas/vuelta = 0,045 deg):
        TIM3 (PC6/PC7), TIM4 (PB6/PB7), TIM2 (PA0/PA1).  La bomba de vacio pasa de PD15 a PE5 (PD15 es CH4 de TIM4).
    * INDICE Z (PE0/PE1/PE2): se muestrea en la ISR a 20 kHz y se GUARDA la cuenta en que aparece. El homing ahora es
        final de carrera + indice Z: tras tocar los finales, los 3 brazos se alejan juntos y despacio hasta que cada encoder da su
        indice (orden J), guardan esa cuenta (orden X) y vuelven a los finales. Asi el cero de los encoders queda en la posicion de
        homing que dan los finales y el indice Z recuerda "donde esta" ese homing con la resolucion de 1 cuenta.
    * LAZO CERRADO EN CASCADA (orden M 1), a 1 kHz dentro de la ISR:
          referencia (posicion + velocidad, la manda el MPC de la Raspberry cada 20 ms, orden C; el firmware la interpola con un
          polinomio cubico)  ->  PD de POSICION  ->  referencia de velocidad  ->  PI de VELOCIDAD  ->  pasos/s del generador.
        La realimentacion es el encoder (posicion) y su velocidad (observador alfa-beta).  Ganancias: orden T.
    * Seguridad: si el error de seguimiento (o la diferencia encoder - pasos mandados) pasa de W cuentas, para todo ("err seguimiento").
  Orden de la lectura de este archivo: configuracion -> generador de pasos (ISR) -> encoders y lazo -> homing -> protocolo.
  Lo que NO se ha podido probar sin la placa: ver LEEME_ENCODERS_CASCADA.md.

  Del firmware 3 (para quien lo compare):  port del firmware Arduino v3 (delta_arduino.ino). El protocolo es el mismo, byte a byte.

  El PC (Python) calcula la cinematica inversa y manda SEGMENTOS "ve a estas posiciones en X ms".
  La placa genera los pulsos STEP/DIR con una interrupcion de temporizador (TIM7 @ TICK_HZ): movimiento suave.
  Mismo generador que la v3: acumulador de fase por motor que NO se reinicia entre segmentos, cola de segmentos,
  ultimo tick con posicion final exacta, limites suaves, HOMING contra los finales de carrera (comando H) y proteccion
  por perdida de referencia.

  Que cambia respecto al Arduino (y por que):
    * Temporizador: HardwareTimer sobre TIM7 (TIM6/TIM7 no los usa nadie salvo tone()/Servo, que aqui no se usan:
      la libreria Servo de STM32duino usa TIM7 y romperia el generador de pasos; la bomba usa PWM de hardware, ver BOMBA_SERVO).
      Prioridad 0 (la mas alta) > USB (1): el USB nunca retrasa un paso.
    * Pines: escritura directa al registro BSRR del puerto (un solo ciclo de bus, sin digitalWrite).
    * Esperas de microsegundos dentro de la ISR: contador de ciclos DWT (no depende de interrupciones).
    * Comunicacion: USB nativo (CDC) por defecto. Una placa con USB nativo NO se reinicia al abrir el puerto, asi que
      el reinicio de estado y el aviso "listo DELTA-FW 3" se hacen al detectar que el PC levanta DTR (= abrio el
      puerto), igual que haria el auto-reset del Arduino. Al cerrar el puerto (DTR baja) los motores se paran.
    * Mas velocidad: TICK_HZ = 20000 y MAX_SPS = 8000 (el Python los lee con el comando V y se adapta solo).
    * Acumulador de fase de 64 bit (Q32) en vez de 32 bit (Q16): la velocidad por tick ya no se trunca, asi que los pulsos
      salen equiespaciados con error < 1 tick aun a muy baja velocidad (en el AVR de 8 bit no habia presupuesto para esto).
    * Salidas configurables: nivel invertido y/o colector abierto (para cablear al DM556 en anodo comun a 5 V,
      porque la STM32 saca 3.3 V). Ver LEEME_STM32F4VE.md.
    * Comando nuevo opcional "I": diagnostico del tiempo maximo de la ISR (no lo usa el Python).
    * ENA de los DM556 (un pin por driver) y VENTOSA (bomba + electrovalvula NC) para pick & place: comandos E, B, Y.
      ARRANQUE DE ENA: al energizar o resetear la placa los drivers quedan DESHABILITADOS (motores libres) hasta que llega "E 1"
      (la Raspberry lo manda cuando termina de arrancar y justo antes del homing). Asi, al energizar los DM556 despues de que la
      placa haya configurado sus pines, NO arrancan sujetando. Abrir o cerrar el puerto no cambia ENA (los brazos no caen si el
      programa del PC se reinicia). Para el comportamiento antiguo (arrancan habilitados): ENA_ARRANQUE_HABILITADO 1.
      ESTADO SEGURO de la ventosa (arranque, reinicio por DTR, cierre del puerto): bomba APAGADA y valvula CERRADA.
      El paro (S, paro de emergencia, perdida de referencia) NO suelta la pieza.

  CONEXIONES POR DEFECTO (cambialas abajo si quieres; ver tabla y advertencias en LEEME_STM32F4VE.md):
        STEP : PE9 , PE11, PE13   (motor 1, 2, 3)         -> PUL- (o PUL+) de cada DM556
        DIR  : PE8 , PE10, PE12   (motor 1, 2, 3)         -> DIR- (o DIR+)
        FIN DE CARRERA: PD8, PD9, PD10 (contacto a GND, INPUT_PULLUP, activo en LOW)
        ENA  : PD11, PD13, PD14   (motor 1, 2, 3)         -> ENA- (o ENA+) de cada DM556   (USE_ENABLE_PIN)
        VENTOSA: PE5 = bomba de vacio (antes PD15: ahora TIM4 cuenta el encoder 2), PE14 = electrovalvula normalmente cerrada   (USE_VENTOSA)
        ENCODER A / B / Z: motor 1 = PC6 / PC7 / PE0, motor 2 = PB6 / PB7 / PE1, motor 3 = PA0 / PA1 / PE2   (USE_ENCODER)
        PD12 = paro de emergencia opcional (USE_ESTOP)
        LED D2 de la placa (PA6): encendido = robot con referencia (homing hecho)
  Convenio de pasos (igual que el original): DIR=HIGH => pasos POSITIVOS => se acerca al final de carrera.
  Al alejarse del sensor los pasos son NEGATIVOS: rango valido [-X, 0].

  PROTOCOLO (texto, una orden por linea, una linea de respuesta final):
    V                      -> "DELTA-FW 3 tick=.. maxsps=.. qn=.. frac=.. ena=0|1 vent=0|1"  (ena/vent: que opciones trae este firmware)
    H                      -> HOMING (bloqueante; manda lineas "# ..." de progreso y al final "ok"|"err ..")
    F                      -> "fc a b c"  (1 = final presionado)
    L lo1 hi1 lo2 hi2 lo3 hi3 -> fija limites suaves [pasos]. Sin esto NO se mueve.
    G p1 p2 p3 ms          -> encola segmento: ir a posiciones ABSOLUTAS en ms. Las posiciones van en 1/FRAC de paso
                              (FRAC=64), es decir  pasos x 64.   Responde "ok <huecos_libres>" | "busy" | "err .."
    ?                      -> "st p1 p2 p3 libres activo homed vacios ena bomba valvula"
                              (vacios = veces que la cola se agoto en pleno movimiento; ena/bomba/valvula: 1 = habilitado / encendida / energizada=ABIERTA)
    S                      -> PARO: vacia la cola y se queda sujetando (tambien aborta el homing). NO toca la ventosa.
    Z                      -> declara la posicion actual como CERO (solo si REQUIRE_HOMING=0)
    E 0|1                  -> ENA de los 3 drivers: 1 = habilitar (sujetan), 0 = deshabilitar (motores LIBRES: los brazos pueden caer).
                              Tras energizar la placa estan DESHABILITADOS (ENA_ARRANQUE_HABILITADO 0): hay que mandar "E 1" antes de H o G.
                              Deshabilitar vacia la cola e invalida la referencia (hay que repetir H). Mientras esten deshabilitados
                              G y H responden "err deshabilitado". Habilitar espera ENA_RETARDO_MS antes de contestar "ok".
                              (solo si USE_ENABLE_PIN=1; si no: "err sin_pin_enable")
    B 0|1                  -> bomba de vacio apagada / encendida (solo si USE_VENTOSA=1; si no: "err sin_ventosa")
    Y 0|1 [ms]             -> electrovalvula normalmente cerrada: 1 = energizada (ABIERTA), 0 = cerrada. Con "ms" (1..VALVULA_MAX_MS) el
                              firmware la vuelve a cerrar SOLO pasado ese tiempo (pulso de soltado; no depende del PC).
    R                      -> rearmar tras un paro de emergencia
    I                      -> "isr max_us=.. periodo_us=.. cpu_mhz=.."  (diagnostico; reinicia el maximo)

  ORDENES NUEVAS DEL FIRMWARE 4 (necesitan USE_ENCODER 1; si no: "err sin_encoder"):
    Q                      -> "enc c1 c2 c3 e1 e2 e3 v1 v2 v3 u1 u2 u3"   c = cuentas del encoder (relativas al cero, con el signo de K),
                              e = error de seguimiento [cuentas] (lazo cerrado: referencia - medida; lazo abierto: medida - pasos*cpp),
                              v = velocidad medida [cuentas/s] (solo con M 1), u = velocidad de pasos mandada [pasos/s] (solo con M 1)
    X                      -> "idx v1 c1 v2 c2 v3 c3"   v = 1 si se vio el indice Z en el ultimo homing; c = su cuenta relativa al cero (posicion de homing)
    N [c1 c2 c3]           -> "ok"   pone el cero de los encoders: sin argumentos la posicion actual pasa a ser la cuenta 0; con ellos, la cuenta actual pasa a valer c_i
    K <cpp_q16> <s1> <s2> <s3> -> "ok"  cuentas de encoder por paso (x65536; con 25000 pasos/rev y 8000 cuentas/vuelta: 0.32 -> 20972) y signo (+1/-1) de cada encoder
    W <cuentas> <0|1>      -> "ok"   umbral del error de seguimiento y si PARA al pasarlo (1) o solo avisa (0)
    J <pasos>              -> "ok"   cuantos pasos se alejan los brazos buscando el indice Z en el homing (0 = no buscar el indice)
    D [entra sale]         -> "ok" | "zm entra sale"   zona muerta EN REPOSO del lazo cerrado [cuentas]: con la referencia quieta el motor sujeta (cero pulsos) mientras
                              |error| <= entra y solo corrige si |error| > sale durante 50 ms (por defecto 1.25 y 2.0; "D 0 0" la quita). Evita que el ruido del encoder haga bailar el brazo
    M 0|1                  -> "ok"   0 = lazo abierto (orden G), 1 = lazo cerrado en cascada (orden C). Solo con el robot quieto y con homing
    T [kpp kdp kpv kiv alfa beta slew vmax] -> "ok" | "tun ..."   ganancias: PD posicion (kpp [1/s], kdp), PI velocidad (kpv, kiv [1/s]), observador (alfa, beta),
                              limite de aceleracion de la velocidad mandada (slew [cuentas/s^2]) y de velocidad (vmax [cuentas/s]). Sin argumentos: las devuelve
    C p1 p2 p3 v1 v2 v3 ms -> "ok <huecos> c1 c2 c3 v1 v2 v3"  segmento de referencia (solo con M 1): posicion final [1/16 de cuenta], velocidad final [cuentas/s]
                              y duracion [ms]; la referencia entre un segmento y el siguiente es un polinomio cubico (Hermite)
    ?                      -> "st p1 p2 p3 libres activo homed vacios ena bomba valvula c1 c2 c3 seg lazo rvacios"   (seg = 1 tras un paro por seguimiento)

  COMPILAR (Arduino IDE con el paquete "STM32 MCU based boards" de STMicroelectronics; compilado y probado con la 3.0.0):
    Board            : Generic STM32F4 series
    Board part number: Black F407VE
    U(S)ART support  : Enabled (generic 'Serial')
    USB support      : CDC (generic 'Serial' supersede U(S)ART)   (tambien sirve "CDC (no generic 'Serial')")
    Upload method    : STM32CubeProgrammer (DFU) por el USB de la placa, o STM32CubeProgrammer (SWD) / OpenOCD STLink con un ST-Link
*/
#include <Arduino.h>

// ===================== CONFIGURACION (edita aqui) =====================
// ---- Pines (nombres de pin de la placa: PE9, PD8, ...). STEP y DIR en el mismo puerto = mas rapido, pero no es obligatorio.
const uint8_t PIN_STEP[3] = { PE9, PE11, PE13 };
const uint8_t PIN_DIR[3] = { PE8, PE10, PE12 };
const uint8_t PIN_FC[3] = { PD8, PD9, PD10 };
#define FC_ACTIVO LOW  // nivel cuando el final de carrera esta presionado (contacto a GND + INPUT_PULLUP)

#define USE_ESTOP 0              // 1 = leer un paro de emergencia en PIN_ESTOP
const uint8_t PIN_ESTOP = PD12;  // contacto NC a GND: si se abre => PARO (INPUT_PULLUP)

#define USE_LED 1       // 1 = LED de la placa encendido cuando hay referencia (homing hecho)
#define LED_ACTIVO LOW  // LED D2/D3 de la placa negra F407VE: se enciende con nivel BAJO

// ---- Etapa de salida hacia el driver (STEP, DIR y ENA)
#define SALIDA_COLECTOR_ABIERTO 1  // 1 = pines en colector abierto (open-drain): para cablear PUL+/DIR+/ENA+ a +5 V (anodo comun)
#define SALIDA_INVERTIDA 1         // 1 = nivel fisico invertido (solo STEP y DIR). Con colector abierto en anodo comun: poner 1
                                   //     (el pin tira a GND = optoacoplador encendido = "pulso")

// ---- ENA de los DM556: UN pin por driver (cada optoacoplador de ENA pide ~7-16 mA; tres en un solo pin sobrecargarian el pin).
//      Si prefieres un pin comun, repite el mismo pin y pon un buffer (ULN2003 / transistor) entre la placa y los tres ENA.
#define USE_ENABLE_PIN 1  // 1 = el firmware gobierna ENA (comando E, estado en '?').  0 = ENA sin conectar: siempre habilitados
const uint8_t PIN_EN[3] = { PD11, PD13, PD14 };
// EN_ACTIVO = nivel FISICO del pin que HABILITA el driver.  Regla del DM556: si por el optoacoplador de ENA circula corriente el
// driver queda DESHABILITADO (motor libre); sin corriente, o sin conectar, queda HABILITADO.
//   * Cableado A (ENA+ a +5 V, ENA- al pin, colector abierto): pin suelto/alto = sin corriente = habilitado  -> HIGH
//   * Cableado B/C (ENA+ al pin, ENA- a GND, salida push-pull): pin bajo = sin corriente = habilitado       -> LOW
// ESTA POLARIDAD NO SE HA PODIDO PROBAR CON TU DRIVER: verificala (LEEME_STM32F4VE.md, "Verificar ENA"): con el motor alimentado,
// "E 1" debe dejar el eje DURO y "E 0" LIBRE. Si sale al reves, define EN_ACTIVO con el valor contrario.
#ifndef EN_ACTIVO
#if SALIDA_COLECTOR_ABIERTO
#define EN_ACTIVO HIGH
#else
#define EN_ACTIVO LOW
#endif
#endif
#define ENA_RETARDO_MS 100         // espera tras habilitar, antes de contestar "ok" (la corriente del motor se restablece)
#define ENA_ARRANQUE_HABILITADO 0  // 0 = al energizar / resetear la placa los drivers quedan DESHABILITADOS (motores libres) hasta recibir "E 1".
                                   //     Es lo que hace que, al energizar los DM556 despues de que la placa arranco, NO arranquen sujetando.
                                   // 1 = arrancan HABILITADOS (sujetando), como con ENA sin conectar.  Sin USE_ENABLE_PIN siempre estan habilitados.

// ---- Ventosa (pick & place): bomba de vacio + electrovalvula normalmente cerrada (NC)
//      Cada salida maneja un MODULO (de 3 pines: GND, VCC, senal; o MOSFET de nivel logico / rele), nunca la carga directamente.
#define USE_VENTOSA 1              // 0 = sin ventosa (B e Y contestan "err sin_ventosa")
const uint8_t PIN_BOMBA = PE5;     // senal del modulo de la bomba     (PE5 = TIM9 CH1; PD15 ya no: TIM4 cuenta el encoder 2)
const uint8_t PIN_VALVULA = PE14;  // senal del modulo de la electrovalvula (PE14 = TIM1 CH4)

// Tipo de senal que espera CADA modulo (se elige por separado para la bomba y para la valvula):
//   *_SERVO 1 = senal de SERVO: pulso de 0,5-2,5 ms cada 20 ms (50 Hz), la misma que genera Servo.write() / writeMicroseconds()
//               de Arduino. Es lo que esperan los drivers tipo servo / ESC de 3 pines (GND, VCC, senal), que con un nivel fijo
//               HIGH/LOW NO reaccionan. Se genera con el PWM DE HARDWARE del temporizador de cada pin (sin CPU, sin jitter).
//               NO se usa la libreria Servo: en esta placa usa TIM7, el mismo temporizador del generador de pasos.
//   *_SERVO 0 = NIVEL DIGITAL directo: el pin queda en HIGH o en LOW (BOMBA_ACTIVO / VALVULA_ACTIVO). Para una electrovalvula con
//               MOSFET, rele o modulo de nivel.
#define BOMBA_SERVO 1    // la bomba: driver tipo servo (500 us = apagada, 2500 us = maximo)
#define VALVULA_SERVO 1  // la electrovalvula: tambien tipo servo (500 us = cerrada, 2500 us = abre). Comprobado con prueba_valvula.ino: el modulo abre con 2500 us.
                         //   (0 = nivel directo HIGH / LOW, solo para un modulo de rele o MOSFET)
// -- modo servo: anchos de pulso en MICROSEGUNDOS que entiende el driver (los que usabas con Servo.writeMicroseconds en Arduino):
//    500 us = apagada / cerrada,  2500 us = bomba al maximo / valvula abierta.
//    Potencia de la bomba: us = 500 + 20 x porcentaje (por ejemplo 60 % -> 1700 us): pon ese valor en BOMBA_US_ON.
//    (Si usabas Servo.write(grados): 0 grados = 544 us y 180 grados = 2400 us.)
#define BOMBA_US_OFF 500        // apaga la bomba (tambien es la senal de reposo al arrancar, al abrir/cerrar el puerto y al caerse el USB)
#define BOMBA_US_ON 2500        // enciende la bomba
#define VALVULA_US_OFF 500      // (solo con VALVULA_SERVO 1) CIERRA la valvula; tambien es la senal de reposo
#define VALVULA_US_ON 2500      // (solo con VALVULA_SERVO 1) ENERGIZA (ABRE) la valvula
#define SERVO_PERIODO_US 20000  // 20 ms = 50 Hz, como la libreria Servo
// -- modo digital (*_SERVO 0): nivel del pin que activa cada salida
#define BOMBA_ACTIVO HIGH               // nivel del pin que ENCIENDE la bomba     (modulo MOSFET: HIGH;  modulo de rele "activo en bajo": LOW)
#define VALVULA_ACTIVO HIGH             // nivel del pin que ENERGIZA (ABRE) la valvula. HIGH = abierta, LOW = cerrada; con un rele "activo en bajo": LOW
const uint16_t VALVULA_MAX_MS = 10000;  // duracion maxima de un pulso temporizado "Y 1 <ms>"

// ---- Puerto de comunicacion
#define USAR_USB 1             // 1 = USB nativo de la placa (CDC);  0 = USART1 (PA9=TX, PA10=RX) con adaptador USB-serie
#define USAR_DTR 1             // 1 = el PC levanta DTR al abrir el puerto (pyserial lo hace) -> reinicio de estado + banner.
                               //     0 = ignorar DTR (solo si tu programa no lo levanta; entonces NO hay reinicio al abrir)
const uint32_t BAUD = 115200;  // solo cuenta para la UART; el USB ignora la velocidad

// ---- Homing y protecciones (igual que el original)
#define REQUIRE_HOMING 1                 // 1 = no se mueve hasta hacer H (recomendado). 0 = permite usar Z
#define HOME_DIR_LEVEL HIGH              // nivel LOGICO de DIR que ACERCA el brazo al final de carrera
#ifndef PASOS_REV_CFG
#define PASOS_REV_CFG 25000
#endif
const long PASOS_REV = PASOS_REV_CFG;  // debe coincidir con los tres DM556 y la Pi
struct Sal;  // los prototipos automaticos de Arduino se generan antes de la definicion
// Conserva la velocidad angular y los recorridos de la puesta en marcha a 3200 pasos/vuelta.
constexpr long pasosHoming(long pasos_base) {
  return (pasos_base * PASOS_REV + 1600L) / 3200L;
}
constexpr uint16_t medioPeriodoHoming(long us_base) {
  return (uint16_t)((us_base * 3200L + PASOS_REV - 1) / PASOS_REV);
}
const uint16_t HOMING_US_RAPIDO = medioPeriodoHoming(2000);
const uint16_t HOMING_US_LENTO = medioPeriodoHoming(3000);
const long MAX_PASOS_APROX = pasosHoming(1500);
const long MAX_PASOS_RETRO = pasosHoming(1500);
const long MARGEN_LIBERAR = pasosHoming(40);
const int32_t FC_TOL_PASOS = pasosHoming(80);

// ---- Generador de pasos
#ifndef TICK_HZ_CFG
#define TICK_HZ_CFG 20000
#endif
const uint32_t TICK_HZ = TICK_HZ_CFG;  // frecuencia del generador de pasos (1 paso max. por tick). 20 kHz sobra para NEMA23
const int32_t FRAC = 64;               // sub-pasos por paso en el comando G (potencia de 2)
#define FRAC_BITS 6                    //   log2(FRAC)
#define QSH 32                         // el acumulador de fase es Q32: 2^32 = 1 paso
static_assert((1 << FRAC_BITS) == 64, "FRAC debe ser 2^FRAC_BITS");
const uint16_t MAX_SPS = 8000;  // pasos/s maximos por motor (debe ser < TICK_HZ)
const uint8_t QN = 24;          // tamano de la cola (hay QN-1 huecos utiles)
const uint8_t T_DIR_US = 6;     // tiempo DIR->STEP que exige el driver [us] (DM556: >= 5 us)
const uint8_t T_PULSO_US = 4;   // ancho del pulso STEP [us] (DM556: >= 2.5 us)
#define TIM_TICK TIM7           // temporizador del generador de pasos (TIM6 tambien sirve)

// ---- Encoders incrementales (GHST58-6G2000BMP526: 2000 pulsos por canal, A/B/Z): A y B en modo x4 POR HARDWARE (un temporizador por encoder),
//      indice Z muestreado en la ISR del generador de pasos (20 kHz).  A y B tienen que ser CH1 y CH2 del MISMO temporizador.
#define USE_ENCODER 1                            // 0 = sin encoders: las ordenes Q X N K W J M T C contestan "err sin_encoder"
#define USE_INDICE 1                             // 1 = leer el indice Z (PIN_ENC_Z) y guardar su cuenta en el homing;  0 = solo A/B
const uint8_t PIN_ENC_A[3] = { PC6, PB6, PA0 };  // A = CH1 de TIM3 / TIM4 / TIM2
const uint8_t PIN_ENC_B[3] = { PC7, PB7, PA1 };  // B = CH2 del mismo temporizador
const uint8_t PIN_ENC_Z[3] = { PE0, PE1, PE2 };  // indice: un pulso por vuelta
#define ENC_TIM_1 TIM3                           // temporizador del encoder 1 (y su funcion alterna de los pines: TIM2 -> AF1, TIM3 / TIM4 / TIM5 -> AF2)
#define ENC_TIM_2 TIM4
#define ENC_TIM_3 TIM2
#define ENC_AF_1 GPIO_AF2_TIM3
#define ENC_AF_2 GPIO_AF2_TIM4
#define ENC_AF_3 GPIO_AF1_TIM2
#define ENC_FILTRO 4                // filtro digital de A y B (0..15). Sube si hay ruido: se comen flancos si te pasas
#define ENC_PULL 0                  // 1 = pull-up interna en A/B/Z (encoder de colector abierto);  0 = sin resistencia (salida push-pull)
#define Z_ACTIVO HIGH               // nivel del pin Z mientras dura el indice
const int32_t ENC_CPR = 8000;       // cuentas por vuelta (2000 pulsos x 4): solo informativo (orden V)
const long INDICE_BUSCA_PASOS = 0;  // pasos que se alejan los brazos buscando el indice Z en el homing. 0 = no buscar (la Raspberry lo fija con J)

// ---- Lazo cerrado en cascada (orden M 1): PD de posicion -> PI de velocidad, a CTRL_HZ, dentro de la ISR del generador de pasos
#define USE_LAZO 1      // 0 = sin lazo cerrado (solo lazo abierto con G y la vigilancia del error de seguimiento)
#define CTRL_HZ 1000    // frecuencia de los lazos (TICK_HZ debe ser multiplo)
const uint8_t RQN = 8;  // segmentos de referencia en cola (orden C)
// Zona muerta EN REPOSO del lazo cerrado (sujetar): un paso son cpp (0.32) cuentas y el encoder tiene ruido de +-1 cuenta o mas (vibracion del
// motor, rizado del driver). Sin zona muerta el lazo "corrige" ese ruido con pasos enteros, ida y vuelta, y el brazo acaba un paso mas abajo.
//   Con la referencia quieta, el motor SUJETA (cero pulsos) mientras |error| <= ENTRA; solo vuelve a corregir si |error| > SALE durante
//   ZM_CONFIRMA_MS seguidos (histeresis + confirmacion: un pico de ruido no basta, un brazo que cede de verdad si).
//   ENTRA = 1.25 cuentas, umbral conservado frente al ruido y la cuantizacion del encoder. En movimiento no actua.
//   0 y 0 = sin zona muerta (comportamiento anterior). Se cambia en vivo con la orden D.
const float ZM_ENTRA_CUENTAS = 1.25f;  // [cuentas] entra en "sujetar" cuando el error baja de aqui
const float ZM_SALE_CUENTAS = 2.0f;    // [cuentas] sale de "sujetar" (corrige) cuando el error pasa de aqui ...
const uint16_t ZM_CONFIRMA_MS = 50;    // ... durante este tiempo seguido [ms]
// ======================================================================

#if USAR_USB
#if !defined(USBD_USE_CDC)
#error "Activa USB: Herramientas > USB support (if available) > CDC (generic 'Serial' supersede U(S)ART)"
#endif
#define IO SerialUSB
#else
#define IO Serial1  // USART1: PA9 = TX, PA10 = RX (en este variante)
#endif

struct Seg {
  int64_t vq[3];
  int64_t fin[3];
  uint32_t ticks;
};  // vq: velocidad [pasos/tick] en Q32; fin: posicion final en Q32

struct Sal {
  GPIO_TypeDef *gp;
  uint32_t m;
};  // un pin de salida: puerto + mascara de bit

static Seg cola[QN];
static volatile uint8_t qh = 0, qt = 0;        // qh: lee la ISR, qt: escribe el loop
static volatile bool activo = false;           // hay un segmento ejecutandose
static volatile int32_t pos[3] = { 0, 0, 0 };  // posicion ejecutada [pasos]
static int64_t ultimo[3] = { 0, 0, 0 };        // objetivo del ultimo segmento encolado [Q32 pasos]
static volatile int64_t pq[3] = { 0, 0, 0 };   // posicion del generador en Q32 [pasos]; NUNCA se reinicia entre segmentos
static volatile uint16_t vacios = 0;           // cola agotada en pleno movimiento (si sube: el PC no llega a tiempo)
static volatile bool moviendo = false;
static Sal sStep[3], sDir[3];
static int32_t lim_lo[3] = { 0, 0, 0 }, lim_hi[3] = { 0, 0, 0 };
static bool limites_ok = false;
static bool paro_emerg = false;
static bool homed = false;
static volatile int8_t dir_isr[3] = { 0, 0, 0 };  // sentido que la ISR cree que tienen los pines DIR (0 = desconocido)
static bool paro_serial = false;
static bool ena_on = true;                      // drivers habilitados (logico). Sin USE_ENABLE_PIN siempre true
static bool bomba_on = false, valv_on = false;  // ventosa: bomba encendida / valvula energizada (= ABIERTA)
static bool valv_temp = false;
static uint32_t valv_fin __attribute__((unused)) = 0;  // pulso temporizado de la valvula (millis() final)
static uint32_t ciclos_us = 168;                       // ciclos de CPU por microsegundo (se calcula en setup)
static volatile uint32_t isr_max_ciclos = 0;           // diagnostico: duracion maxima del cuerpo de la ISR
static bool dtr_prev __attribute__((unused)) = false;
static char lineaBuf[72];
static uint8_t lineaN = 0;
static HardwareTimer *tmr = nullptr;

static inline uint8_t libres() {
  uint8_t h, t;
  noInterrupts();
  h = qh;
  t = qt;
  interrupts();
  return (uint8_t)(QN - 1 - ((t - h + QN) % QN));
}

// ------------------------------------------------------------ capa de hardware
// Espera de microsegundos con el contador de ciclos DWT: funciona dentro de la ISR y no depende de SysTick.
static inline void esperaUs(uint32_t us) {
  uint32_t t0 = DWT->CYCCNT, n = us * ciclos_us;
  while ((uint32_t)(DWT->CYCCNT - t0) < n) {}
}

// Nivel LOGICO (1 = "alto" del protocolo) -> pin fisico, aplicando SALIDA_INVERTIDA. BSRR: bits 0-15 ponen, 16-31 bajan.
static inline void salida(const Sal &s, bool nivel) {
  bool fis = SALIDA_INVERTIDA ? !nivel : nivel;
  s.gp->BSRR = fis ? s.m : (s.m << 16);
}

static Sal crearSal(uint8_t pin) {
  PinName pn = digitalPinToPinName(pin);
  Sal s;
  s.gp = get_GPIO_Port(STM_PORT(pn));
  s.m = (1UL << STM_PIN(pn));
  return s;
}

// ------------------------------------------------------------ encoders, indice Z y lazo cerrado en cascada
#if USE_ENCODER
static TIM_TypeDef *const ENC_TIM[3] = { ENC_TIM_1, ENC_TIM_2, ENC_TIM_3 };
static const uint32_t ENC_AF[3] = { ENC_AF_1, ENC_AF_2, ENC_AF_3 };
static volatile int32_t encExt[3] = { 0, 0, 0 };  // cuentas acumuladas de 32 bit (con el signo de K ya aplicado). El contador del temporizador es de 16 bit: se extiende aqui
static uint16_t encUlt[3] = { 0, 0, 0 };          // ultima lectura del contador de 16 bit
static int8_t encSg[3] = { 1, 1, 1 };             // signo del encoder: +1 si al dar pasos POSITIVOS las cuentas suben
static int32_t encCero[3] = { 0, 0, 0 };          // encExt en la posicion de homing
static float cpp = (float)ENC_CPR / (float)PASOS_REV;  // cuentas de encoder por paso (8000/25000 = 0.32)
#if USE_INDICE
static Sal zPin[3];
static bool zPrev[3] = { false, false, false };
#endif
static volatile bool zArm[3] = { false, false, false };    // esperando el indice (solo durante la busqueda del homing)
static volatile bool zVisto[3] = { false, false, false };  // se vio el indice en el ultimo homing
static volatile int32_t zCnt[3] = { 0, 0, 0 };             // encExt en el instante del indice
static long idxBusca = INDICE_BUSCA_PASOS;
static int32_t W_cuentas = 200;         // umbral del error de seguimiento [cuentas] (200 = 9 grados con 8000 cuentas/vuelta)
static bool W_para = true;              // true: parar al pasarlo;  false: solo avisar
static volatile bool paro_seg = false;  // paro por error de seguimiento (hasta R)
static volatile bool aviso_seg = false;
static volatile uint8_t paro_motor = 0;
static volatile int32_t paro_valor = 0;

static inline int32_t encPos(uint8_t i) {
  return encExt[i] - encCero[i];
}

// Se llama en CADA tick (20 kHz): extiende el contador de 16 bit y vigila el indice Z.  Contar a 20 kHz hace imposible perder una vuelta del contador.
static inline void encMuestrear() {
  for (uint8_t i = 0; i < 3; i++) {
    uint16_t c = (uint16_t)ENC_TIM[i]->CNT;
    encExt[i] += (int32_t)encSg[i] * (int32_t)(int16_t)(uint16_t)(c - encUlt[i]);
    encUlt[i] = c;
#if USE_INDICE
    bool z = ((zPin[i].gp->IDR & zPin[i].m) != 0) == (Z_ACTIVO == HIGH);
    if (z && !zPrev[i] && zArm[i]) {
      zCnt[i] = encExt[i];
      zVisto[i] = true;
      zArm[i] = false;
    }
    zPrev[i] = z;
#endif
  }
}

static void encRelojOn(TIM_TypeDef *T) {
  if (T == TIM2) __HAL_RCC_TIM2_CLK_ENABLE();
  else if (T == TIM3) __HAL_RCC_TIM3_CLK_ENABLE();
  else if (T == TIM4) __HAL_RCC_TIM4_CLK_ENABLE();
  else if (T == TIM5) __HAL_RCC_TIM5_CLK_ENABLE();
}

static void encPinAF(uint8_t pin, uint32_t af) {
  pinMode(pin, ENC_PULL ? INPUT_PULLUP : INPUT);  // esto activa el reloj del puerto
  PinName pn = digitalPinToPinName(pin);
  GPIO_InitTypeDef g = {};
  g.Pin = (uint32_t)(1UL << STM_PIN(pn));
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = ENC_PULL ? GPIO_PULLUP : GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = af;
  HAL_GPIO_Init(get_GPIO_Port(STM_PORT(pn)), &g);
}

static void encIniciar() {  // modo x4: SMS = 011, TI1 y TI2 como entradas, contador de 16 bit
  for (uint8_t i = 0; i < 3; i++) {
    encPinAF(PIN_ENC_A[i], ENC_AF[i]);
    encPinAF(PIN_ENC_B[i], ENC_AF[i]);
    TIM_TypeDef *T = ENC_TIM[i];
    encRelojOn(T);
    T->CR1 = 0;
    T->PSC = 0;
    T->ARR = 0xFFFF;
    T->CNT = 0;
    T->CCMR1 = (1UL << 0) | (1UL << 8) | ((uint32_t)ENC_FILTRO << 4) | ((uint32_t)ENC_FILTRO << 12);  // CC1S = CC2S = 01 (TI1 / TI2) y filtro
    T->CCER = 0;                                                                                      // sin inversion de polaridad
    T->SMCR = 3;                                                                                      // SMS = 011: cuenta en los dos flancos de los dos canales
    T->CR1 = 1;                                                                                       // CEN
    encUlt[i] = (uint16_t)T->CNT;
#if USE_INDICE
    pinMode(PIN_ENC_Z[i], ENC_PULL ? INPUT_PULLUP : INPUT);
    zPin[i] = crearSal(PIN_ENC_Z[i]);
    zPrev[i] = ((zPin[i].gp->IDR & zPin[i].m) != 0) == (Z_ACTIVO == HIGH);
#endif
  }
}
#endif  // USE_ENCODER

#if USE_ENCODER && USE_LAZO
// Referencia del lazo cerrado: segmentos (posicion y velocidad FINALES + duracion) que manda la Raspberry (orden C). Entre dos segmentos la
// referencia es un polinomio cubico de Hermite (continuo en posicion y velocidad). Si la cola se agota se queda parada en el ultimo punto.
struct RefSeg {
  float p[3];
  float v[3];
  float dur;
};
static RefSeg rq[RQN];
static volatile uint8_t rqh = 0, rqt = 0;     // rqh: lee la ISR, rqt: escribe el loop
static volatile bool lazo = false;            // modo lazo cerrado activo
static float rp0[3], rv0[3], rp1[3], rv1[3];  // inicio y final del segmento en curso [cuentas, cuentas/s]
static float rT = 0.0f, rD = 0.0f;
static bool rAct = false;
static float pref[3], vref[3];                 // referencia de ESTE instante [cuentas, cuentas/s]
static float qh_[3], vh_[3];                   // observador alfa-beta de la posicion y la velocidad medidas
static float iacc[3], vcmd[3];                 // integral del PI de velocidad y velocidad mandada (limitada en aceleracion) [cuentas/s]
static float uSps[3];                          // velocidad de pasos mandada [pasos/s]
static volatile int64_t vqL[3] = { 0, 0, 0 };  // lo mismo en Q32 pasos por tick: lo que consume el generador
static volatile uint16_t rvacios = 0;          // la cola de referencia se agoto en pleno movimiento
static bool rmoviendo = false;
static float kpp = 20.0f, kdp = 0.0f;                               // PD de posicion: kpp [1/s]  (cuentas/s por cuenta de error), kdp (sobre el error de velocidad)
static float kpv = 0.4f, kiv = 4.0f;                                // PI de velocidad: kpv (adimensional), kiv [1/s]
static float alfa = 0.4f, beta = 0.06f;                             // observador de la medida
static float slew = 40000.0f, vmaxc = 2500.0f;                      // limites de la velocidad mandada: aceleracion [cuentas/s^2] y velocidad [cuentas/s]
static float zmEntra = ZM_ENTRA_CUENTAS, zmSale = ZM_SALE_CUENTAS;  // zona muerta en reposo [cuentas] (orden D)
static bool zmAct[3] = { false, false, false };                     // true = ese motor esta sujetando (dentro de la zona muerta, sin pulsos)
static uint16_t zmCnt[3] = { 0, 0, 0 };                             // ticks seguidos con |error| > SALE (para confirmar la salida)
const uint32_t CTRL_DIV = TICK_HZ / CTRL_HZ;
static_assert(TICK_HZ % CTRL_HZ == 0, "TICK_HZ debe ser multiplo de CTRL_HZ");
static const float Q32_TICK = 4294967296.0f / (float)TICK_HZ;  // pasos/s -> Q32 pasos por tick

static void lazoFalla(uint8_t motor, float err) {  // desde la ISR: frena en seco y deja el aviso para el loop()
  for (uint8_t i = 0; i < 3; i++) {
    vqL[i] = 0;
    vcmd[i] = 0.0f;
    iacc[i] = 0.0f;
    uSps[i] = 0.0f;
  }
  rqh = rqt;
  rAct = false;
  rmoviendo = false;
  paro_motor = motor;
  paro_valor = (int32_t)err;
  paro_seg = true;
}

static void lazoControl() {  // un paso de los lazos (CTRL_HZ). Corre dentro de la ISR
  const float dt = 1.0f / (float)CTRL_HZ;
  // 1) observador alfa-beta de la medida del encoder
  for (uint8_t i = 0; i < 3; i++) {
    float m = (float)encPos(i);
    float qp = qh_[i] + vh_[i] * dt, r = m - qp;
    qh_[i] = qp + alfa * r;
    vh_[i] += (beta / dt) * r;
  }
  // 2) referencia: segmento en curso (el final de uno es el inicio del siguiente)
  rT += dt;
  for (;;) {
    if (rAct) {
      if (rT < rD) break;
      rT -= rD;
      rAct = false;
    }
    if (rqh == rqt) {
      rT = 0.0f;
      break;
    }
    const RefSeg &s = rq[rqh];
    for (uint8_t i = 0; i < 3; i++) {
      rp0[i] = rp1[i];
      rv0[i] = rv1[i];
      rp1[i] = s.p[i];
      rv1[i] = s.v[i];
    }
    rD = s.dur;
    rqh = (uint8_t)((rqh + 1) % RQN);
    rAct = true;
    rmoviendo = true;
  }
  if (rAct) {
    float u = rT / rD, u2 = u * u, u3 = u2 * u;
    float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f, h10 = u3 - 2.0f * u2 + u, h01 = -2.0f * u3 + 3.0f * u2, h11 = u3 - u2;
    float d00 = 6.0f * u2 - 6.0f * u, d10 = 3.0f * u2 - 4.0f * u + 1.0f, d01 = -d00, d11 = 3.0f * u2 - 2.0f * u;
    for (uint8_t i = 0; i < 3; i++) {
      pref[i] = h00 * rp0[i] + h10 * rD * rv0[i] + h01 * rp1[i] + h11 * rD * rv1[i];
      vref[i] = (d00 * rp0[i] + d10 * rD * rv0[i] + d01 * rp1[i] + d11 * rD * rv1[i]) / rD;
    }
  } else {
    for (uint8_t i = 0; i < 3; i++) {
      pref[i] = rp1[i];
      vref[i] = 0.0f;
    }
    if (rmoviendo) {
      rvacios++;
      rmoviendo = false;
    }
  }
  // 3) por motor: PD de posicion -> referencia de velocidad -> PI de velocidad -> velocidad de pasos
  const bool reposo = !rAct;  // sin segmento en curso ni en cola: la referencia esta quieta
  for (uint8_t i = 0; i < 3; i++) {
    float e = pref[i] - qh_[i];
    if (fabsf(e) > (float)W_cuentas) {
      if (W_para) {
        lazoFalla(i, e);
        return;
      }
      aviso_seg = true;
      paro_motor = i;
      paro_valor = (int32_t)e;
    }
    // zona muerta en reposo: dentro de ella el motor SUJETA (cero pulsos, integral a cero); con histeresis (entra a ENTRA, sale a SALE)
    if (reposo && zmSale > 0.0f) {
      float ae = fabsf(e);
      if (zmAct[i]) {
        if (ae > zmSale) {
          if (++zmCnt[i] >= (uint16_t)((uint32_t)ZM_CONFIRMA_MS * CTRL_HZ / 1000U)) {
            zmAct[i] = false;
            zmCnt[i] = 0;
          }
        } else zmCnt[i] = 0;
      } else if (ae <= zmEntra) {
        zmAct[i] = true;
        zmCnt[i] = 0;
      }
    } else {
      zmAct[i] = false;
      zmCnt[i] = 0;
    }
    if (zmAct[i]) {
      vcmd[i] = 0.0f;
      iacc[i] = 0.0f;
      uSps[i] = 0.0f;
      vqL[i] = 0;
      continue;
    }
    float w = vref[i] + kpp * e + kdp * (vref[i] - vh_[i]);  // PD de posicion: referencia de velocidad
    if (w > vmaxc) w = vmaxc;
    else if (w < -vmaxc) w = -vmaxc;
    float ev = w - vh_[i];
    float vc = w + kpv * ev + iacc[i];  // PI de velocidad (con prealimentacion w)
    float dv = vc - vcmd[i], dm = slew * dt;
    if (dv > dm) dv = dm;
    else if (dv < -dm) dv = -dm;
    vcmd[i] += dv;
    float sps = vcmd[i] / cpp;  // cuentas/s -> pasos/s
    const float smax = 0.98f * (float)MAX_SPS;
    bool sat = false;
    if (sps > smax) {
      sps = smax;
      sat = true;
    } else if (sps < -smax) {
      sps = -smax;
      sat = true;
    }
    int32_t p = pos[i];
    if ((sps > 0.0f && p >= lim_hi[i]) || (sps < 0.0f && p <= lim_lo[i])) {
      sps = 0.0f;
      vcmd[i] = 0.0f;
      sat = true;
    }            // limites suaves
    if (!sat) {  // integracion condicional (anti-windup)
      iacc[i] += kiv * ev * dt;
      float lim = 0.25f * vmaxc;
      if (iacc[i] > lim) iacc[i] = lim;
      else if (iacc[i] < -lim) iacc[i] = -lim;
    }
    uSps[i] = sps;
    vqL[i] = (int64_t)(sps * Q32_TICK);
  }
}

static void lazoIniciar() {  // al entrar en lazo cerrado: referencia = donde esta, todo en reposo
  for (uint8_t i = 0; i < 3; i++) {
    float m = (float)encPos(i);
    qh_[i] = m;
    vh_[i] = 0.0f;
    iacc[i] = 0.0f;
    vcmd[i] = 0.0f;
    uSps[i] = 0.0f;
    vqL[i] = 0;
    zmAct[i] = false;
    zmCnt[i] = 0;
    rp0[i] = rp1[i] = pref[i] = m;
    rv0[i] = rv1[i] = vref[i] = 0.0f;
  }
  rqh = rqt = 0;
  rAct = false;
  rT = 0.0f;
  rD = 0.0f;
  rmoviendo = false;
  rvacios = 0;
}

static void lazoParar() {  // frena en seco y la referencia queda donde esta la medida (con las interrupciones cerradas)
  for (uint8_t i = 0; i < 3; i++) {
    vqL[i] = 0;
    vcmd[i] = 0.0f;
    iacc[i] = 0.0f;
    uSps[i] = 0.0f;
    rp0[i] = rp1[i] = pref[i] = qh_[i];
    rv0[i] = rv1[i] = vref[i] = 0.0f;
  }
  rqh = rqt;
  rAct = false;
  rT = 0.0f;
  rmoviendo = false;
}
#endif  // USE_ENCODER && USE_LAZO

#if !USE_ENCODER || !USE_LAZO
static const bool lazo = false;
#endif

// ------------------------------------------------------------ generador de pasos
//  Cada motor tiene un acumulador de fase pq (Q32 pasos). En cada tick se le suma la velocidad del segmento y se emite
//  un pulso cuando round(pq) cambia. La fase y la parte fraccionaria se conservan de un segmento al siguiente, de modo
//  que la velocidad es continua y los pulsos quedan equiespaciados.
static inline void dirBit(uint8_t i, bool alto) {
  salida(sDir[i], alto);
}

// Art. 2: el DM556 necesita entre 70 y 120 us de DIR estable antes del pulso (medido: dir_03_art2_barrido).
// Tras cada cambio de DIR se retienen los pulsos de ese motor DIR_TICKS ticks, sin bloquear la ISR.
const uint8_t DIR_TICKS = 5;  // 5 x 50 us = 250 us
static uint8_t retiene[3] = { 0, 0, 0 };

static inline void emitirPulsos(uint8_t mask) {
  for (uint8_t i = 0; i < 3; i++)
    if (mask & (1 << i)) salida(sStep[i], true);
  esperaUs(T_PULSO_US);
  for (uint8_t i = 0; i < 3; i++)
    if (mask & (1 << i)) {
      salida(sStep[i], false);
      pos[i] += dir_isr[i];
    }
}

static void tickISR() {
  uint32_t t_ini = DWT->CYCCNT;
  static uint32_t resto = 0;
  static int64_t vq[3], fin[3];
#if USE_ENCODER
  encMuestrear();
#endif
#if USE_ENCODER && USE_LAZO
  if (lazo) {  // lazo cerrado: la velocidad de pasos la fija el PI cada CTRL_DIV ticks; sin cola de segmentos
    static uint32_t div = 0;
    if (++div >= CTRL_DIV) {
      div = 0;
      lazoControl();
    }
    bool cambio = false;
    for (uint8_t i = 0; i < 3; i++) {
      int64_t v = vqL[i];
      if (v != 0) {
        int8_t nd = (v < 0) ? -1 : 1;
        if (nd != dir_isr[i]) {
          dir_isr[i] = nd;
          dirBit(i, nd > 0);
          retiene[i] = DIR_TICKS;
          cambio = true;
        }
      }
    }
    if (cambio) esperaUs(T_DIR_US);
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 3; i++) {
      int64_t p = pq[i] + vqL[i];
      pq[i] = p;
      int32_t idx = (int32_t)((p + (1LL << (QSH - 1))) >> QSH);
      if (retiene[i]) retiene[i]--;
      else if (idx != pos[i] && (idx > pos[i] ? 1 : -1) == dir_isr[i]) mask |= (1 << i);
    }
    if (mask) emitirPulsos(mask);
    uint32_t dt = DWT->CYCCNT - t_ini;
    if (dt > isr_max_ciclos) isr_max_ciclos = dt;
    return;
  }
#endif

  if (!activo) {
    if (qh == qt) {
      uint8_t pend = 0;  // completar los pasos que quedaron retenidos al vaciarse la cola
      for (uint8_t i = 0; i < 3; i++) {
        int32_t idx = (int32_t)((pq[i] + (1LL << (QSH - 1))) >> QSH);
        if (retiene[i]) retiene[i]--;
        else if (idx != pos[i] && (idx > pos[i] ? 1 : -1) == dir_isr[i]) pend |= (1 << i);
      }
      if (pend) {
        emitirPulsos(pend);
        return;
      }
      if (moviendo) {
        vacios++;
        moviendo = false;
      }
      return;
    }
    __asm volatile("" ::
                     : "memory");  // no leer cola[] antes de haber visto qh != qt
    const Seg &s = cola[qh];
    resto = s.ticks;
    bool cambio = false, mov = false;
    for (uint8_t i = 0; i < 3; i++) {
      vq[i] = s.vq[i];
      fin[i] = s.fin[i];
      if (vq[i] != 0) {
        mov = true;
        int8_t nd = (vq[i] < 0) ? -1 : 1;
        if (nd != dir_isr[i]) {
          dir_isr[i] = nd;
          dirBit(i, nd > 0);
          retiene[i] = DIR_TICKS;
          cambio = true;
        }
      }
    }
    moviendo = mov;
    if (cambio) esperaUs(T_DIR_US);
    qh = (uint8_t)((qh + 1) % QN);
    activo = true;
  }

  resto--;
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 3; i++) {
    int64_t p = (resto == 0) ? fin[i] : (pq[i] + vq[i]);  // en el ultimo tick se clava la posicion final exacta
    pq[i] = p;
    int32_t idx = (int32_t)((p + (1LL << (QSH - 1))) >> QSH);                      // posicion redondeada a paso entero
    if (retiene[i]) retiene[i]--;
    else if (idx != pos[i] && (idx > pos[i] ? 1 : -1) == dir_isr[i]) mask |= (1 << i);  // solo si coincide con el sentido de DIR
  }
  if (mask) emitirPulsos(mask);
  if (resto == 0) activo = false;

  uint32_t dt = DWT->CYCCNT - t_ini;
  if (dt > isr_max_ciclos) isr_max_ciclos = dt;
}

// ------------------------------------------------------------ utilidades
static void parar() {  // vacia la cola y sujeta donde esta
  noInterrupts();
  qh = qt;
  activo = false;
  moviendo = false;
#if USE_ENCODER && USE_LAZO
  lazoParar();  // en lazo cerrado: sin velocidad de pasos y referencia = donde esta la medida
#endif
  for (uint8_t i = 0; i < 3; i++) {
    pq[i] = (int64_t)pos[i] << QSH;
    ultimo[i] = pq[i];
  }
  interrupts();
}

static void salirLazo() {  // vuelve al lazo abierto (orden G). La referencia de pasos queda donde esta el motor
#if USE_ENCODER && USE_LAZO
  noInterrupts();
  lazoParar();
  lazo = false;
  for (uint8_t i = 0; i < 3; i++) {
    pq[i] = (int64_t)pos[i] << QSH;
    ultimo[i] = pq[i];
  }
  qh = qt;
  activo = false;
  moviendo = false;
  interrupts();
#endif
}

static void ledReferencia(bool encendido) {
#if USE_LED && defined(LED_BUILTIN)
  bool alto = (LED_ACTIVO == HIGH) ? encendido : !encendido;
  digitalWrite(LED_BUILTIN, alto ? HIGH : LOW);
#else
  (void)encendido;
#endif
}

// ------------------------------------------------------------ ENA de los drivers y ventosa
#if USE_ENABLE_PIN
static void enaFisico(bool habilitar) {  // pone el nivel de los 3 pines ENA (sin esperas ni efectos secundarios)
  bool alto = (EN_ACTIVO == HIGH) ? habilitar : !habilitar;
  for (uint8_t i = 0; i < 3; i++) digitalWrite(PIN_EN[i], alto ? HIGH : LOW);
  ena_on = habilitar;
}
#endif

#if USE_VENTOSA && (BOMBA_SERVO || VALVULA_SERVO)
// PWM de hardware en el temporizador PROPIO de cada pin (PE5: TIM9 CH1, PE14: TIM1 CH4): periodo SERVO_PERIODO_US y ancho de pulso en us.
// Una vez iniciado, el temporizador sigue generando pulsos solo: cambiar el estado es escribir un registro de comparacion.
// Indice 0 = bomba, 1 = valvula (solo se usan los que tengan *_SERVO 1).
static HardwareTimer *srvTmr[2] = { nullptr, nullptr };
static uint32_t srvCan[2] = { 0, 0 };

static void servoIniciar(uint8_t i, uint8_t pin, uint32_t us) {
  PinName pn = digitalPinToPinName(pin);
  TIM_TypeDef *inst = (TIM_TypeDef *)pinmap_peripheral(pn, PinMap_PWM);  // el temporizador que trae ese pin como PWM
  if (inst == nullptr || inst == TIM_TICK) return;                       // pin sin PWM (o el del generador de pasos): no se genera senal
  srvCan[i] = STM_PIN_CHANNEL(pinmap_function(pn, PinMap_PWM));
  srvTmr[i] = new HardwareTimer(inst);
  srvTmr[i]->setMode(srvCan[i], TIMER_OUTPUT_COMPARE_PWM1, pn);
  srvTmr[i]->setOverflow(SERVO_PERIODO_US, MICROSEC_FORMAT);
  srvTmr[i]->setCaptureCompare(srvCan[i], us, MICROSEC_COMPARE_FORMAT);
  srvTmr[i]->resume();
}

static void servoEscribir(uint8_t i, uint32_t us) {
  if (srvTmr[i] != nullptr) srvTmr[i]->setCaptureCompare(srvCan[i], us, MICROSEC_COMPARE_FORMAT);
}
#endif

static void bombaSet(bool on) {
#if USE_VENTOSA
#if BOMBA_SERVO
  servoEscribir(0, on ? BOMBA_US_ON : BOMBA_US_OFF);
#else
  bool alto = (BOMBA_ACTIVO == HIGH) ? on : !on;
  digitalWrite(PIN_BOMBA, alto ? HIGH : LOW);
#endif
#endif
  bomba_on = on;
}

static void valvulaSet(bool on) {  // on = energizar = ABRIR (la valvula es normalmente cerrada). Cancela un pulso en curso
#if USE_VENTOSA
#if VALVULA_SERVO
  servoEscribir(1, on ? VALVULA_US_ON : VALVULA_US_OFF);
#else
  bool alto = (VALVULA_ACTIVO == HIGH) ? on : !on;
  digitalWrite(PIN_VALVULA, alto ? HIGH : LOW);
#endif
#endif
  valv_on = on;
  valv_temp = false;
}

static void ventosaSegura() {
  bombaSet(false);
  valvulaSet(false);
}  // estado seguro: bomba apagada, valvula cerrada

// Deja el firmware como recien arrancado (lo que haria el auto-reset de un Arduino al abrir el puerto), salvo ENA (ver abajo).
static void reiniciarEstado() {
  noInterrupts();
  qh = qt = 0;
  activo = false;
  moviendo = false;
  vacios = 0;
  for (uint8_t i = 0; i < 3; i++) {
    pos[i] = 0;
    pq[i] = 0;
    ultimo[i] = 0;
    dir_isr[i] = 0;
  }
  interrupts();
#if USE_ENCODER
  salirLazo();
  paro_seg = false;
  aviso_seg = false;
  for (uint8_t i = 0; i < 3; i++) {
    encCero[i] = encExt[i];
    zVisto[i] = false;
    zArm[i] = false;
  }
#endif
  limites_ok = false;
  homed = false;
  paro_emerg = false;
  paro_serial = false;
  lineaN = 0;
  ledReferencia(false);
  // ENA no se toca aqui: el arranque lo fija setup() y abrir / cerrar el puerto (DTR) lo conserva (si no, al reiniciar el programa del PC los brazos caerian)
  ventosaSegura();
}

static void banner() {
  IO.println(F("listo DELTA-FW 4"));
  IO.print(F("# STM32F407 tick="));
  IO.print(TICK_HZ);
  IO.print(F(" Hz, CPU "));
  IO.print(ciclos_us);
  IO.println(F(" MHz"));
#if USE_ENCODER
  IO.print(F("# encoders x4 "));
  IO.print(ENC_CPR);
  IO.print(F(" cuentas/vuelta, indice Z "));
  IO.print(USE_INDICE ? F("SI") : F("no"));
  IO.print(F(", lazo cerrado "));
  IO.print((USE_LAZO) ? F("SI") : F("no"));
  IO.println();
#endif
#if USE_VENTOSA  // asi se ve (Monitor Serie) que firmware esta cargado y con que valores
  IO.print(F("# ventosa: bomba "));
#if BOMBA_SERVO
  IO.print(F("SERVO "));
  IO.print((uint32_t)(1000000UL / SERVO_PERIODO_US));
  IO.print(F(" Hz apagada/encendida = "));
  IO.print((uint32_t)BOMBA_US_OFF);
  IO.print(F("/"));
  IO.print((uint32_t)BOMBA_US_ON);
  IO.print(F(" us"));
  if (srvTmr[0] == nullptr) IO.print(F(" ERROR: el pin no tiene PWM"));
#else
  IO.print(F("DIGITAL (encendida = "));
  IO.print(BOMBA_ACTIVO == HIGH ? F("HIGH") : F("LOW"));
  IO.print(F(")"));
#endif
  IO.print(F(" | valvula "));
#if VALVULA_SERVO
  IO.print(F("SERVO "));
  IO.print((uint32_t)(1000000UL / SERVO_PERIODO_US));
  IO.print(F(" Hz cerrada/abierta = "));
  IO.print((uint32_t)VALVULA_US_OFF);
  IO.print(F("/"));
  IO.print((uint32_t)VALVULA_US_ON);
  IO.print(F(" us"));
  if (srvTmr[1] == nullptr) IO.print(F(" ERROR: el pin no tiene PWM"));
#else
  IO.print(F("DIGITAL (abierta = "));
  IO.print(VALVULA_ACTIVO == HIGH ? F("HIGH") : F("LOW"));
  IO.print(F(")"));
#endif
  IO.println();
#endif
}

// Vigila la conexion USB: el PC abrio el puerto (DTR sube) -> reinicio + banner; lo cerro (DTR baja) -> paro.
static void vigilarEnlace() {
#if USAR_USB && USAR_DTR
  bool d = IO.dtr();
  if (d && !dtr_prev) {
    reiniciarEstado();
    banner();
  } else if (!d && dtr_prev) {
    parar();
    salirLazo();
    paro_serial = true;
    homed = false;
    limites_ok = false;
    ledReferencia(false);
    ventosaSegura();
  }
  dtr_prev = d;
#endif
}

// ------------------------------------------------------------ homing (basado en tu codigo)
static inline bool fcPresionado(uint8_t i) {
  return digitalRead(PIN_FC[i]) == FC_ACTIVO;
}

static void revisarParoSerial() {  // una 'S' durante el homing lo aborta (tambien si el PC cierra el puerto)
  vigilarEnlace();
  while (IO.available() > 0) {
    char c = (char)IO.read();
    if (c == 's' || c == 'S') {
      paro_serial = true;
      return;
    }
  }
}

// Confirma los tres contactos con los motores quietos antes de fijar el cero.
static const char *confirmarFinalesHoming() {
  const uint32_t esperaMaxUs = 30000;
  const uint32_t estabilidadUs = 5000;
  const uint32_t inicio = micros();
  uint32_t ultimoInactivo = inicio;
  uint8_t inactivos = 0;
  uint8_t observadosInactivos = 0;
  do {
    revisarParoSerial();
    if (paro_serial) return "err abortado";
    inactivos = 0;
    for (uint8_t i = 0; i < 3; i++)
      if (!fcPresionado(i)) inactivos |= 1U << i;
    observadosInactivos |= inactivos;
    const uint32_t ahora = micros();
    if (inactivos) ultimoInactivo = ahora;
    else if (ahora - ultimoInactivo >= estabilidadUs) return nullptr;
    esperaUs(100);
  } while (micros() - inicio < esperaMaxUs);

  for (uint8_t i = 0; i < 3; i++) {
    if (!(observadosInactivos & (1U << i))) continue;
    IO.print(F("# M"));
    IO.print(i + 1);
    IO.println(F(": final inactivo durante la confirmacion de homing"));
  }
  return "err final_no_activado";
}

static void pulsoHoming(const bool mueve[3], uint16_t us) {
  for (uint8_t i = 0; i < 3; i++)
    if (mueve[i]) salida(sStep[i], true);
  esperaUs(us);
  for (uint8_t i = 0; i < 3; i++)
    if (mueve[i]) salida(sStep[i], false);
  esperaUs(us);
}

// Mueve los 3 motores en bloque, cada uno hasta cumplir su condicion, y cuenta los pasos que dio cada uno.
//   hacia = true : acercarse al final (se detiene cada motor al PRESIONAR su final)
//   hacia = false: alejarse (cada motor sigue hasta LIBERAR su final y luego MARGEN_LIBERAR pasos mas,
//                  para que el contacto quede bien suelto y no rebote en el borde)
static bool moverHasta(bool hacia, uint16_t us, long maxPasos, long margen) {
  IO.println(hacia ? F("# aproximando a los finales...") : F("# retrocediendo para liberar los finales..."));
  for (uint8_t i = 0; i < 3; i++) salida(sDir[i], hacia ? (HOME_DIR_LEVEL == HIGH) : (HOME_DIR_LEVEL != HIGH));
  esperaUs(250);  // Art. 2: ver DIR_TICKS
  bool listo[3] = { false, false, false };
  long extra[3] = { 0, 0, 0 }, dados[3] = { 0, 0, 0 };
  // La primera deteccion gobierna el movimiento. Estas lecturas solo diagnostican
  // si la entrada cambio de nuevo mientras terminaban los otros motores.
  bool cambioTrasDetectar[3] = { false, false, false };
  bool ok = false;
  for (long n = 0; n < maxPasos + margen; n++) {
    revisarParoSerial();
    if (paro_serial) return false;
    bool mueve[3] = { false, false, false };
    bool todos = true;
    for (uint8_t i = 0; i < 3; i++) {
      const bool condicion = fcPresionado(i) == hacia;
      if (!listo[i] && condicion) listo[i] = true;
      else if (listo[i] && !condicion) cambioTrasDetectar[i] = true;
      if (!listo[i]) {
        if (n < maxPasos) mueve[i] = true;
      } else if (!hacia && extra[i] < margen) {
        mueve[i] = true;
        extra[i]++;
      }  // margen tras liberar
      if (mueve[i]) {
        todos = false;
        dados[i]++;
      } else if (!listo[i]) todos = false;  // aun no cumple y no puede moverse mas
    }
    bool terminado = listo[0] && listo[1] && listo[2];
    if (terminado && !hacia)
      for (uint8_t i = 0; i < 3; i++)
        if (extra[i] < margen) terminado = false;
    if (terminado) {
      ok = true;
      break;
    }
    if (todos) break;
    pulsoHoming(mueve, us);
  }
  bool activoAlCerrar[3];
  for (uint8_t i = 0; i < 3; i++) {
    activoAlCerrar[i] = fcPresionado(i);
    if (listo[i] && activoAlCerrar[i] != hacia) cambioTrasDetectar[i] = true;
  }
  for (uint8_t i = 0; i < 3; i++) {
    IO.print(F("# M"));
    IO.print(i + 1);
    IO.print(F(": "));
    IO.print(dados[i]);
    IO.print(F(" pasos, detectado="));
    IO.print(listo[i] ? 1 : 0);
    IO.print(F(" activo_al_cerrar="));
    IO.print(activoAlCerrar[i] ? 1 : 0);
    IO.print(F(" cambio_tras_detectar="));
    IO.print(cambioTrasDetectar[i] ? 1 : 0);
    IO.print(F(", "));
    if (hacia) IO.println(activoAlCerrar[i] ? F("final ACTIVADO") : F("NO alcanzo el final"));
    else IO.println(activoAlCerrar[i] ? F("SIGUE PRESIONADO") : F("liberado"));
  }
  return ok;
}

#if USE_ENCODER && USE_INDICE
// Fase 3 del homing: con los finales ya presionados, los 3 brazos se alejan JUNTOS (mismo numero de pasos: la plataforma no se tuerce) y
// despacio hasta que cada encoder da su indice Z (o hasta idxBusca pasos); la cuenta de cada indice queda guardada (orden X).
// Despues vuelven a los finales: el cero de los encoders se pone alli (en la orden H), asi que "cuenta del indice" = donde esta el
// indice Z respecto a la posicion de homing que dan los finales.  Si un indice no aparece, no pasa nada: se usa el final de carrera.
static const char *buscarIndice() {
  IO.println(F("# fase 3: buscando el indice Z de los encoders (los brazos se alejan despacio) ..."));
  int32_t ini[3];
  noInterrupts();
  for (uint8_t i = 0; i < 3; i++) {
    ini[i] = encExt[i];
    zVisto[i] = false;
    zArm[i] = true;
  }
  interrupts();
  for (uint8_t i = 0; i < 3; i++) salida(sDir[i], HOME_DIR_LEVEL != HIGH);  // alejarse del final
  esperaUs(250);  // Art. 2: ver DIR_TICKS
  const bool todos[3] = { true, true, true };
  long n = 0;
  while (n < idxBusca) {
    revisarParoSerial();
    if (paro_serial) {
      for (uint8_t i = 0; i < 3; i++) zArm[i] = false;
      return "err abortado";
    }
    if (zVisto[0] && zVisto[1] && zVisto[2]) break;
    pulsoHoming(todos, HOMING_US_LENTO);
    n++;
  }
  for (uint8_t i = 0; i < 3; i++) {
    zArm[i] = false;
    IO.print(F("# M"));
    IO.print(i + 1);
    IO.print(F(": indice Z "));
    if (zVisto[i]) {
      IO.print(F("encontrado, a "));
      IO.print((long)(zCnt[i] - ini[i]));
      IO.println(F(" cuentas del final"));
    } else IO.println(F("NO encontrado (se usa el final de carrera)"));
  }
  if (!moverHasta(true, HOMING_US_LENTO, n + pasosHoming(200), 0)) return paro_serial ? "err abortado" : "err retorno_indice";  // de vuelta a los finales
  return nullptr;
}
#endif

static const char *hacerHoming() {
  paro_serial = false;
#if USE_ENCODER && USE_INDICE
  noInterrupts();
  for (uint8_t i = 0; i < 3; i++) {
    zVisto[i] = false;
    zArm[i] = false;
  }
  interrupts();  // X solo habla del homing en curso
#endif
  bool alguno = false;
  for (uint8_t i = 0; i < 3; i++)
    if (fcPresionado(i)) alguno = true;
  if (alguno) {  // 1. liberar los que ya esten presionados
    IO.println(F("# hay finales activados al inicio"));
    if (!moverHasta(false, HOMING_US_LENTO, MAX_PASOS_RETRO, MARGEN_LIBERAR)) return paro_serial ? "err abortado" : "err liberar_inicio";
  }
  IO.println(F("# fase 1: aproximacion rapida"));  // 2. aproximacion rapida
  if (!moverHasta(true, HOMING_US_RAPIDO, MAX_PASOS_APROX, 0)) return paro_serial ? "err abortado" : "err aproximacion_rapida";
  if (!moverHasta(false, HOMING_US_LENTO, MAX_PASOS_RETRO, MARGEN_LIBERAR)) return paro_serial ? "err abortado" : "err retroceso";  // 3. retroceso
  IO.println(F("# fase 2: aproximacion lenta"));                                                                                    // 4. aproximacion lenta
  if (!moverHasta(true, HOMING_US_LENTO, MAX_PASOS_APROX, 0)) return paro_serial ? "err abortado" : "err aproximacion_lenta";
  const char *confirmacion = confirmarFinalesHoming();
  if (confirmacion) return confirmacion;
#if USE_ENCODER && USE_INDICE
  if (idxBusca > 0) {  // 6. indice Z de los encoders (guarda su cuenta) y vuelta a los finales
    const char *e = buscarIndice();
    if (e) return e;
    return confirmarFinalesHoming();
  }
#endif
  return nullptr;  // exito
}

static bool leer_enteros(char *p, long *v, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    char *fin;
    v[i] = strtol(p, &fin, 10);
    if (fin == p) return false;
    p = fin;
  }
  return true;
}

static uint8_t contar_enteros(char *p, long *v, uint8_t max) __attribute__((unused));
static uint8_t contar_enteros(char *p, long *v, uint8_t max) {  // lee hasta `max` enteros; devuelve cuantos encontro
  uint8_t n = 0;
  while (n < max) {
    char *fin;
    long x = strtol(p, &fin, 10);
    if (fin == p) break;
    v[n++] = x;
    p = fin;
  }
  return n;
}

#if USE_ENCODER && USE_LAZO
static uint8_t leer_floats(char *p, float *v, uint8_t max) {  // lee hasta `max` numeros decimales; devuelve cuantos encontro
  uint8_t n = 0;
  while (n < max) {
    char *fin;
    float x = strtof(p, &fin);
    if (fin == p) break;
    v[n++] = x;
    p = fin;
  }
  return n;
}
#endif

static void procesar(char *l) {
  long v[6];
  switch (l[0]) {
    case 'V':
      IO.print(F("DELTA-FW 4 tick="));
      IO.print(TICK_HZ);
      IO.print(F(" maxsps="));
      IO.print(MAX_SPS);
      IO.print(F(" qn="));
      IO.print(QN);
      IO.print(F(" frac="));
      IO.print(FRAC);
      IO.print(F(" ena="));
      IO.print(USE_ENABLE_PIN);
      IO.print(F(" vent="));
      IO.print(USE_VENTOSA);
      IO.print(F(" spr="));
      IO.print(PASOS_REV);
#if USE_ENCODER
      IO.print(F(" enc=1 cpr="));
      IO.print(ENC_CPR);
      IO.print(F(" idx="));
      IO.print(USE_INDICE);
      IO.print(F(" lazo="));
      IO.print(USE_LAZO);
#else
      IO.print(F(" enc=0"));
#endif
      IO.println();
      break;

    case 'H':
      {
        if (activo || qh != qt) {
          IO.println(F("err ocupado"));
          break;
        }
        if (paro_emerg) {
          IO.println(F("err estop"));
          break;
        }
#if USE_ENCODER
        if (paro_seg) {
          IO.println(F("err seguimiento"));
          break;
        }
        if (lazo) {
          IO.println(F("err modo_lazo"));
          break;
        }
#endif
        if (!ena_on) {
          IO.println(F("err deshabilitado"));
          break;
        }
        homed = false;
        limites_ok = false;
        ledReferencia(false);
        const char *e = hacerHoming();
        if (e) {
          IO.println(e);
          break;
        }
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) {
          pos[i] = 0;
          pq[i] = 0;
          ultimo[i] = 0;
          dir_isr[i] = 0;
        }  // dir_isr=0: la ISR reescribe DIR
#if USE_ENCODER
        for (uint8_t i = 0; i < 3; i++) encCero[i] = encExt[i];  // el cero de los encoders = la posicion de homing
#endif
        vacios = 0;
        moviendo = false;
        interrupts();
        homed = true;
        ledReferencia(true);
        IO.println(F("# HOMING COMPLETADO"));
        IO.println(F("ok"));
        break;
      }

    case 'F':
      IO.print(F("fc "));
      IO.print(fcPresionado(0) ? 1 : 0);
      IO.print(' ');
      IO.print(fcPresionado(1) ? 1 : 0);
      IO.print(' ');
      IO.println(fcPresionado(2) ? 1 : 0);
      break;

    case 'L':
      if (!leer_enteros(l + 1, v, 6)) {
        IO.println(F("err sintaxis"));
        break;
      }
      for (uint8_t i = 0; i < 3; i++) {
        if (v[2 * i] > v[2 * i + 1] || v[2 * i] < -30000L || v[2 * i + 1] > 30000L) {
          IO.println(F("err limites"));
          return;
        }  // 30000 pasos en Q32 caben de sobra en int64
      }
      for (uint8_t i = 0; i < 3; i++) {
        lim_lo[i] = v[2 * i];
        lim_hi[i] = v[2 * i + 1];
      }
      limites_ok = true;
      IO.println(F("ok"));
      break;

    case 'G':
      {
        if (paro_emerg) {
          IO.println(F("err estop"));
          break;
        }
#if USE_ENCODER
        if (paro_seg) {
          IO.println(F("err seguimiento"));
          break;
        }
        if (lazo) {
          IO.println(F("err modo_lazo"));
          break;
        }
#endif
        if (!ena_on) {
          IO.println(F("err deshabilitado"));
          break;
        }
#if REQUIRE_HOMING
        if (!homed) {
          IO.println(F("err sinhoming"));
          break;
        }
#endif
        if (!limites_ok) {
          IO.println(F("err sinlimites"));
          break;
        }
        if (!leer_enteros(l + 1, v, 4)) {
          IO.println(F("err sintaxis"));
          break;
        }
        long ms = v[3];
        if (ms < 5 || ms > 2000) {
          IO.println(F("err tiempo"));
          break;
        }
        uint32_t ticks = (uint32_t)((uint64_t)ms * TICK_HZ / 1000);
        int64_t fin[3], vq[3];
        for (uint8_t i = 0; i < 3; i++) {
          if (v[i] < (long)lim_lo[i] * FRAC || v[i] > (long)lim_hi[i] * FRAC) {
            IO.println(F("err limite"));
            return;
          }
          fin[i] = (int64_t)v[i] << (QSH - FRAC_BITS);  // sub-pasos (1/64) -> Q32
          int64_t dq = fin[i] - ultimo[i];
          int64_t a = dq < 0 ? -dq : dq;
          if (a > (int64_t)(((uint64_t)MAX_SPS * ticks << QSH) / TICK_HZ)) {
            IO.println(F("err vel"));
            return;
          }  // > MAX_SPS pasos/s
          vq[i] = dq / (int64_t)ticks;
        }
        if (libres() == 0) {
          IO.println(F("busy"));
          break;
        }
        uint8_t t = qt;
        for (uint8_t i = 0; i < 3; i++) {
          cola[t].vq[i] = vq[i];
          cola[t].fin[i] = fin[i];
          ultimo[i] = fin[i];
        }
        cola[t].ticks = ticks;
        noInterrupts();
        qt = (uint8_t)((t + 1) % QN);
        interrupts();
        IO.print(F("ok "));
        IO.println(libres());
        break;
      }

    case '?':
      {
        int32_t p[3];
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) p[i] = pos[i];
        bool a = activo;
        uint16_t vac = vacios;
        interrupts();
        IO.print(F("st "));
        IO.print(p[0]);
        IO.print(' ');
        IO.print(p[1]);
        IO.print(' ');
        IO.print(p[2]);
        IO.print(' ');
        IO.print(libres());
        IO.print(' ');
        IO.print(a ? 1 : 0);
        IO.print(' ');
        IO.print(homed ? 1 : 0);
        IO.print(' ');
        IO.print((unsigned)vac);
        IO.print(' ');
        IO.print(ena_on ? 1 : 0);
        IO.print(' ');
        IO.print(bomba_on ? 1 : 0);
        IO.print(' ');
        IO.print(valv_on ? 1 : 0);
#if USE_ENCODER
        {
          int32_t c[3];
          noInterrupts();
          for (uint8_t i = 0; i < 3; i++) c[i] = encPos(i);
          interrupts();
          IO.print(' ');
          IO.print((long)c[0]);
          IO.print(' ');
          IO.print((long)c[1]);
          IO.print(' ');
          IO.print((long)c[2]);
          IO.print(' ');
          IO.print(paro_seg ? 1 : 0);
          IO.print(' ');
          IO.print(lazo ? 1 : 0);
#if USE_LAZO
          IO.print(' ');
          IO.print((unsigned)rvacios);
#else
          IO.print(F(" 0"));
#endif
        }
#endif
        IO.println();
        break;
      }

    case 'S':
      parar();
      IO.println(F("ok"));
      break;

    case 'Z':
#if REQUIRE_HOMING
      IO.println(F("err usa_H"));
      break;
#endif
      if (activo || qh != qt) {
        IO.println(F("err ocupado"));
        break;
      }
      noInterrupts();
      for (uint8_t i = 0; i < 3; i++) {
        pos[i] = 0;
        pq[i] = 0;
        ultimo[i] = 0;
      }
      interrupts();
      limites_ok = false;  // los limites eran relativos al cero anterior
      IO.println(F("ok"));
      break;

    case 'E':
#if USE_ENABLE_PIN
      if (!leer_enteros(l + 1, v, 1)) {
        IO.println(F("err sintaxis"));
        break;
      }
      if (v[0] != 0) {  // habilitar: sujetan; esperar a que se restablezca la corriente
        if (!ena_on) {
          enaFisico(true);
          delay(ENA_RETARDO_MS);
        }
      } else if (ena_on) {  // deshabilitar: sin par de sujecion los brazos pueden caer
        parar();
        salirLazo();
        homed = false;
        limites_ok = false;
        ledReferencia(false);  // la referencia ya no vale: hay que repetir H
        enaFisico(false);
      }
      IO.println(F("ok"));
#else
      IO.println(F("err sin_pin_enable"));
#endif
      break;

    case 'B':  // bomba de vacio
#if USE_VENTOSA
      if (!leer_enteros(l + 1, v, 1)) {
        IO.println(F("err sintaxis"));
        break;
      }
      bombaSet(v[0] != 0);
      IO.println(F("ok"));
#else
      IO.println(F("err sin_ventosa"));
#endif
      break;

    case 'Y':  // electrovalvula NC:  Y 0 = cerrar,  Y 1 = abrir,  Y 1 <ms> = abrir y cerrar sola pasado ese tiempo
#if USE_VENTOSA
      {
        uint8_t n = contar_enteros(l + 1, v, 2);
        if (n < 1) {
          IO.println(F("err sintaxis"));
          break;
        }
        if (v[0] == 0) {
          valvulaSet(false);
          IO.println(F("ok"));
          break;
        }
        if (n >= 2 && (v[1] < 1 || v[1] > (long)VALVULA_MAX_MS)) {
          IO.println(F("err tiempo"));
          break;
        }
        valvulaSet(true);
        if (n >= 2) {
          valv_fin = millis() + (uint32_t)v[1];
          valv_temp = true;
        }
        IO.println(F("ok"));
        break;
      }
#else
      IO.println(F("err sin_ventosa"));
      break;
#endif

    case 'R':
#if USE_ESTOP
      if (digitalRead(PIN_ESTOP) == HIGH) {
        IO.println(F("err estop_abierto"));
        break;
      }
#endif
      paro_emerg = false;
#if USE_ENCODER
      paro_seg = false;
      aviso_seg = false;
#endif
      IO.println(F("ok"));
      break;

    case 'I':
      {  // diagnostico: tiempo maximo del cuerpo de la ISR (sin la entrada/salida de interrupcion)
        uint32_t m;
        noInterrupts();
        m = isr_max_ciclos;
        isr_max_ciclos = 0;
        interrupts();
        IO.print(F("isr max_us="));
        IO.print((float)m / (float)ciclos_us, 2);
        IO.print(F(" periodo_us="));
        IO.print(1000000.0f / (float)TICK_HZ, 1);
        IO.print(F(" cpu_mhz="));
        IO.println(ciclos_us);
        break;
      }

#if USE_ENCODER
    case 'Q':
      {  // cuentas, error de seguimiento, velocidad medida y velocidad de pasos mandada
        long c[3], e[3], vv[3], u[3];
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) {
          c[i] = encPos(i);
#if USE_LAZO
          e[i] = lroundf(lazo ? (pref[i] - qh_[i]) : ((float)c[i] - cpp * (float)pos[i]));
          vv[i] = lazo ? lroundf(vh_[i]) : 0;
          u[i] = lazo ? lroundf(uSps[i]) : 0;
#else
          e[i] = lroundf((float)c[i] - cpp * (float)pos[i]);
          vv[i] = 0;
          u[i] = 0;
#endif
        }
        interrupts();
        IO.print(F("enc"));
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(c[i]);
        }
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(e[i]);
        }
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(vv[i]);
        }
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(u[i]);
        }
        IO.println();
        break;
      }

    case 'X':
      {  // indice Z del ultimo homing: visto y su cuenta relativa a la posicion de homing
        IO.print(F("idx"));
        for (uint8_t i = 0; i < 3; i++) {
          long rel = 0;
          bool vz;
          noInterrupts();
          vz = zVisto[i];
          if (vz) rel = (long)(zCnt[i] - encCero[i]);
          interrupts();
          IO.print(' ');
          IO.print(vz ? 1 : 0);
          IO.print(' ');
          IO.print(rel);
        }
        IO.println();
        break;
      }

    case 'N':
      {  // cero de los encoders
        if (lazo) {
          IO.println(F("err ocupado"));
          break;
        }
        uint8_t n = contar_enteros(l + 1, v, 3);
        if (n != 0 && n != 3) {
          IO.println(F("err sintaxis"));
          break;
        }
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) encCero[i] = encExt[i] - (n == 3 ? (int32_t)v[i] : 0);
        interrupts();
        IO.println(F("ok"));
        break;
      }

    case 'K':
      {  // cuentas por paso (x65536) y signo de cada encoder
        if (lazo) {
          IO.println(F("err ocupado"));
          break;
        }
        if (!leer_enteros(l + 1, v, 4)) {
          IO.println(F("err sintaxis"));
          break;
        }
        if (v[0] < 4096L || v[0] > 4194304L || (v[1] != 1 && v[1] != -1) || (v[2] != 1 && v[2] != -1) || (v[3] != 1 && v[3] != -1)) {
          IO.println(F("err valor"));
          break;
        }
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) {
          int8_t ns = (int8_t)v[1 + i];
          if (ns != encSg[i]) {
            encExt[i] = -encExt[i];
            encCero[i] = -encCero[i];
            zCnt[i] = -zCnt[i];
            encSg[i] = ns;
          }  // espejo: las cuentas ya acumuladas cambian de signo
        }
        cpp = (float)v[0] / 65536.0f;
        interrupts();
        IO.println(F("ok"));
        break;
      }

    case 'W':  // umbral del error de seguimiento
      if (!leer_enteros(l + 1, v, 2)) {
        IO.println(F("err sintaxis"));
        break;
      }
      if (v[0] < 1 || v[0] > 100000L || (v[1] != 0 && v[1] != 1)) {
        IO.println(F("err valor"));
        break;
      }
      W_cuentas = (int32_t)v[0];
      W_para = (v[1] != 0);
      IO.println(F("ok"));
      break;

    case 'J':  // pasos de busqueda del indice Z en el homing
      if (!leer_enteros(l + 1, v, 1)) {
        IO.println(F("err sintaxis"));
        break;
      }
      if (v[0] < 0 || v[0] > 6000L) {
        IO.println(F("err valor"));
        break;
      }
      idxBusca = v[0];
      IO.println(F("ok"));
      break;

#if USE_LAZO
    case 'M':
      {  // lazo abierto (G) / lazo cerrado en cascada (C)
        if (!leer_enteros(l + 1, v, 1)) {
          IO.println(F("err sintaxis"));
          break;
        }
        if (v[0] == 0) {
          if (lazo) salirLazo();
          IO.println(F("ok"));
          break;
        }
        if (lazo) {
          IO.println(F("ok"));
          break;
        }
        if (paro_seg) {
          IO.println(F("err seguimiento"));
          break;
        }
        if (paro_emerg) {
          IO.println(F("err estop"));
          break;
        }
        if (!ena_on) {
          IO.println(F("err deshabilitado"));
          break;
        }
        if (!homed) {
          IO.println(F("err sinhoming"));
          break;
        }
        if (!limites_ok) {
          IO.println(F("err sinlimites"));
          break;
        }
        if (activo || qh != qt) {
          IO.println(F("err ocupado"));
          break;
        }
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) pq[i] = (int64_t)pos[i] << QSH;
        lazoIniciar();
        lazo = true;
        interrupts();
        IO.println(F("ok"));
        break;
      }

    case 'T':
      {  // ganancias del lazo cerrado
        float f[8];
        uint8_t n = leer_floats(l + 1, f, 8);
        if (n == 0) {
          IO.print(F("tun "));
          IO.print(kpp, 4);
          IO.print(' ');
          IO.print(kdp, 4);
          IO.print(' ');
          IO.print(kpv, 4);
          IO.print(' ');
          IO.print(kiv, 4);
          IO.print(' ');
          IO.print(alfa, 4);
          IO.print(' ');
          IO.print(beta, 4);
          IO.print(' ');
          IO.print(slew, 1);
          IO.print(' ');
          IO.println(vmaxc, 1);
          break;
        }
        if (n != 8) {
          IO.println(F("err sintaxis"));
          break;
        }
        for (uint8_t i = 0; i < 8; i++)
          if (!(f[i] >= 0.0f && f[i] < 1.0e7f)) {
            IO.println(F("err valor"));
            return;
          }
        if (f[4] <= 0.0f || f[4] > 1.0f || f[5] > 1.0f || f[6] <= 0.0f || f[7] <= 0.0f) {
          IO.println(F("err valor"));
          break;
        }
        noInterrupts();
        kpp = f[0];
        kdp = f[1];
        kpv = f[2];
        kiv = f[3];
        alfa = f[4];
        beta = f[5];
        slew = f[6];
        vmaxc = f[7];
        interrupts();
        IO.println(F("ok"));
        break;
      }

    case 'D':
      {  // zona muerta en reposo del lazo cerrado [cuentas]: "D" las devuelve, "D entra sale" las cambia, "D 0 0" la quita
        float f[2];
        uint8_t n = leer_floats(l + 1, f, 2);
        if (n == 0) {
          IO.print(F("zm "));
          IO.print(zmEntra, 4);
          IO.print(' ');
          IO.println(zmSale, 4);
          break;
        }
        if (n != 2) {
          IO.println(F("err sintaxis"));
          break;
        }
        if (!(f[0] >= 0.0f && f[1] >= 0.0f && f[0] <= 20.0f && f[1] <= 20.0f) || (f[1] > 0.0f && f[1] < f[0])) {
          IO.println(F("err valor"));
          break;
        }
        noInterrupts();
        zmEntra = f[0];
        zmSale = f[1];
        for (uint8_t i = 0; i < 3; i++) {
          zmAct[i] = false;
          zmCnt[i] = 0;
        }
        interrupts();
        IO.println(F("ok"));
        break;
      }

    case 'C':
      {  // segmento de referencia del lazo cerrado
        if (paro_seg) {
          IO.println(F("err seguimiento"));
          break;
        }  // tras un paro de seguridad se sale del lazo: la causa es esta, no "modo_abierto"
        if (!lazo) {
          IO.println(F("err modo_abierto"));
          break;
        }
        if (paro_emerg) {
          IO.println(F("err estop"));
          break;
        }
        if (!ena_on) {
          IO.println(F("err deshabilitado"));
          break;
        }
        if (!homed) {
          IO.println(F("err sinhoming"));
          break;
        }
        long r[7];
        if (!leer_enteros(l + 1, r, 7)) {
          IO.println(F("err sintaxis"));
          break;
        }
        if (r[6] < 5 || r[6] > 500) {
          IO.println(F("err tiempo"));
          break;
        }
        RefSeg s;
        for (uint8_t i = 0; i < 3; i++) {
          s.p[i] = (float)r[i] / 16.0f;
          s.v[i] = (float)r[3 + i];
          float pasos = s.p[i] / cpp;
          if (pasos < (float)lim_lo[i] - 20.0f || pasos > (float)lim_hi[i] + 20.0f) {
            IO.println(F("err limite"));
            return;
          }
          if (fabsf(s.v[i]) > 1.05f * vmaxc) {
            IO.println(F("err vel"));
            return;
          }
        }
        s.dur = (float)r[6] / 1000.0f;
        uint8_t t = rqt;
        if ((uint8_t)((t + 1) % RQN) == rqh) {
          IO.println(F("busy"));
          break;
        }
        rq[t] = s;
        noInterrupts();
        rqt = (uint8_t)((t + 1) % RQN);
        interrupts();
        long c[3], vv[3];
        uint8_t libres_r;
        noInterrupts();
        for (uint8_t i = 0; i < 3; i++) {
          c[i] = encPos(i);
          vv[i] = lroundf(vh_[i]);
        }
        libres_r = (uint8_t)(RQN - 1 - ((rqt - rqh + RQN) % RQN));
        interrupts();
        IO.print(F("ok "));
        IO.print((unsigned)libres_r);
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(c[i]);
        }
        for (uint8_t i = 0; i < 3; i++) {
          IO.print(' ');
          IO.print(vv[i]);
        }
        IO.println();
        break;
      }
#endif  // USE_LAZO
#endif  // USE_ENCODER

#if !USE_ENCODER || !USE_LAZO
    case 'M':
    case 'T':
    case 'C':
    case 'D':
#endif
#if !USE_ENCODER
    case 'Q':
    case 'X':
    case 'N':
    case 'K':
    case 'W':
    case 'J':
#endif
#if !USE_ENCODER || !USE_LAZO
      IO.println(F("err sin_encoder"));
      break;
#endif

    default: IO.println(F("err comando"));
  }
}

// ------------------------------------------------------------ arduino
void setup() {
#if USE_ENABLE_PIN  // ENA PRIMERO de todo (el nivel se escribe antes de volver el pin salida: sin pulsos ni parpadeos)
  {
    const PinStatus nivel = (PinStatus)(ENA_ARRANQUE_HABILITADO ? EN_ACTIVO : (EN_ACTIVO == HIGH ? LOW : HIGH));
    for (uint8_t i = 0; i < 3; i++) {
      digitalWrite(PIN_EN[i], nivel);
      pinMode(PIN_EN[i], SALIDA_COLECTOR_ABIERTO ? OUTPUT_OPEN_DRAIN : OUTPUT);
      digitalWrite(PIN_EN[i], nivel);
    }
    ena_on = (ENA_ARRANQUE_HABILITADO != 0);
  }
#endif
  ciclos_us = SystemCoreClock / 1000000UL;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  // contador de ciclos DWT (el nucleo ya lo activa; por si acaso)
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  for (uint8_t i = 0; i < 3; i++) {
    sStep[i] = crearSal(PIN_STEP[i]);
    sDir[i] = crearSal(PIN_DIR[i]);
  }
  for (uint8_t i = 0; i < 3; i++) {
    salida(sStep[i], false);
    salida(sDir[i], true);  // nivel inicial antes de configurar el pin como salida
    pinMode(PIN_STEP[i], SALIDA_COLECTOR_ABIERTO ? OUTPUT_OPEN_DRAIN : OUTPUT);
    pinMode(PIN_DIR[i], SALIDA_COLECTOR_ABIERTO ? OUTPUT_OPEN_DRAIN : OUTPUT);
    salida(sStep[i], false);
    salida(sDir[i], true);
    pinMode(PIN_FC[i], INPUT_PULLUP);
  }
#if USE_VENTOSA  // ventosa: arranca en el estado seguro (bomba apagada, valvula cerrada)
#if BOMBA_SERVO
  servoIniciar(0, PIN_BOMBA, BOMBA_US_OFF);  // empieza a sacar la senal de "apagada" de inmediato
#else
  {
    const PinStatus bomba_off = (BOMBA_ACTIVO == HIGH) ? LOW : HIGH;
    digitalWrite(PIN_BOMBA, bomba_off);
    pinMode(PIN_BOMBA, OUTPUT);
    digitalWrite(PIN_BOMBA, bomba_off);
  }
#endif
#if VALVULA_SERVO
  servoIniciar(1, PIN_VALVULA, VALVULA_US_OFF);  // y la de "cerrada"
#else
  {
    const PinStatus valv_off = (VALVULA_ACTIVO == HIGH) ? LOW : HIGH;
    digitalWrite(PIN_VALVULA, valv_off);
    pinMode(PIN_VALVULA, OUTPUT);
    digitalWrite(PIN_VALVULA, valv_off);
  }  // nivel directo: cerrada
#endif
#endif
#if USE_ESTOP
  pinMode(PIN_ESTOP, INPUT_PULLUP);
#endif
#if USE_LED && defined(LED_BUILTIN)
  pinMode(LED_BUILTIN, OUTPUT);
#endif
#if USE_ENCODER
  encIniciar();  // contadores de los encoders (TIM3 / TIM4 / TIM2 en modo x4) e indices Z
#endif
  reiniciarEstado();  // estado inicial limpio (igual que tras un reset)

#if USAR_USB && !USAR_DTR
  IO.dtr(false);  // no exigir DTR para considerar el puerto abierto
#endif
  IO.begin(BAUD);

  tmr = new HardwareTimer(TIM_TICK);  // generador de pasos
  tmr->setOverflow(TICK_HZ, HERTZ_FORMAT);
  tmr->attachInterrupt(tickISR);
  tmr->setInterruptPriority(0, 0);  // la mas alta: por encima del USB (prioridad 1)
  tmr->resume();

#if !USAR_USB || !USAR_DTR
  banner();  // sin DTR no hay "apertura de puerto" que detectar: aviso al arrancar
#endif
}

void loop() {
  vigilarEnlace();
#if USE_VENTOSA
  if (valv_temp && (int32_t)(millis() - valv_fin) >= 0) valvulaSet(false);  // fin del pulso de soltado: la valvula se cierra sola
#endif
#if USE_ESTOP
  if (!paro_emerg && digitalRead(PIN_ESTOP) == HIGH) {
    parar();
    paro_emerg = true;
    IO.println(F("estop"));
  }
#endif
#if USE_ENCODER
  {  // vigilancia del error de seguimiento
    static bool seg_avisado = false;
    static uint32_t t_seg = 0, t_aviso = 0;
    if (paro_seg && !seg_avisado) {
      seg_avisado = true;
      parar();
      salirLazo();
      homed = false;
      limites_ok = false;
      ledReferencia(false);
      IO.print(F("# PARO por error de seguimiento en el motor "));
      IO.print((unsigned)paro_motor + 1);
      IO.print(F(": "));
      IO.print((long)paro_valor);
      IO.println(F(" cuentas. Rearma (R) y repite el homing"));
    } else if (!paro_seg) seg_avisado = false;
    if (aviso_seg && (uint32_t)(millis() - t_aviso) > 1000) {
      aviso_seg = false;
      t_aviso = millis();
      IO.print(F("# AVISO error de seguimiento en el motor "));
      IO.print((unsigned)paro_motor + 1);
      IO.print(F(": "));
      IO.print((long)paro_valor);
      IO.println(F(" cuentas"));
    }
    if (homed && !lazo && !paro_seg && (uint32_t)(millis() - t_seg) >= 10) {  // lazo abierto: encoder contra pasos mandados
      t_seg = millis();
      for (uint8_t i = 0; i < 3; i++) {
        int32_t p, c;
        noInterrupts();
        p = pos[i];
        c = encPos(i);
        interrupts();
        float e = (float)c - cpp * (float)p;
        if (fabsf(e) > (float)W_cuentas) {
          paro_motor = i;
          paro_valor = (int32_t)e;
          if (W_para) paro_seg = true;
          else aviso_seg = true;
        }
      }
    }
  }
#endif
  if (homed) {  // proteccion: un final activo lejos del cero = se perdieron pasos
    for (uint8_t i = 0; i < 3; i++) {
      int32_t p;
      noInterrupts();
      p = pos[i];
      interrupts();
      if (fcPresionado(i) && (p > FC_TOL_PASOS || p < -FC_TOL_PASOS)) {
        parar();
        salirLazo();
        homed = false;
        limites_ok = false;
        ledReferencia(false);
        IO.print(F("# EVENTO final M"));
        IO.print(i + 1);
        IO.println(F(" activo fuera del cero: se perdio la referencia, repite H"));
      }
    }
  }
  while (IO.available()) {
    char c = (char)IO.read();
    if (c == '\n' || c == '\r') {
      if (lineaN) {
        lineaBuf[lineaN] = 0;
        lineaN = 0;
        procesar(lineaBuf);
      }
    } else if (lineaN < sizeof(lineaBuf) - 1) lineaBuf[lineaN++] = c;
    else {
      lineaN = 0;
      IO.println(F("err largo"));
    }
  }
}
