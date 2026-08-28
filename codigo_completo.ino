#include <Arduino.h>

// ======================================================
// PINES
// ======================================================

// EJE Z
const uint8_t STEP_Z = 8;
const uint8_t DIR_Z  = 9;
const uint8_t EN_Z   = 6;

const uint8_t FIN_3 = 4;
const uint8_t FIN_4 = 5;

// INCLINACION
const uint8_t STEP_INC = 10;
const uint8_t DIR_INC  = 11;

const uint8_t FIN_1 = 2;   // Aproximadamente -45 grados
const uint8_t FIN_2 = 3;   // Aproximadamente 0 grados

// LDR
const uint8_t LDR1_PIN = A0;
const uint8_t LDR2_PIN = A1;
const uint8_t LDR3_PIN = A2;
const uint8_t LDR4_PIN = A3;


// ======================================================
// DIRECCIONES
// ======================================================

// Z
const bool DIR_DERECHA   = HIGH;
const bool DIR_IZQUIERDA = LOW;

// INCLINACION
// FIN1 (-45°) -> FIN2 (0°)
const bool DIR_INC_ARRIBA = LOW;

// FIN2 (0°) -> FIN1 (-45°)
const bool DIR_INC_ABAJO = HIGH;


// ======================================================
// LDR
// ======================================================

const uint8_t NUM_MUESTRAS = 20;

const float UMBRAL_ARRANQUE = 0.003;
const float UMBRAL_PARADA   = 0.002;

const uint16_t LUZ_MINIMA = 350;


// ======================================================
// MOTOR Z
// ======================================================

const uint8_t PERIODO_INICIAL_Z = 30;
const uint8_t PERIODO_FINAL_Z   = 15;
const uint8_t PASOS_ACEL_Z      = 8;


// ======================================================
// MOTOR INCLINACION
// ======================================================

const uint8_t PERIODO_INICIAL_INC = 80;
const uint8_t PERIODO_FINAL_INC   = 50;
const uint8_t PASOS_ACEL_INC      = 4;


// ======================================================
// TIEMPOS
// ======================================================

const uint8_t FILTRO_FIN_MS = 20;

const uint16_t ESPERA_FIN_MS = 5000;

const uint16_t PAUSA_CAMBIO_MS = 500;

const uint16_t PAUSA_BUSQUEDA_MS = 500;

const uint16_t ESTABILIZACION_Z_MS = 500;

const uint8_t CONFIRMACIONES_INC = 3;


// ======================================================
// ORDEN Z
// ======================================================

enum OrdenZ : uint8_t
{
  ORDEN_STOP,
  ORDEN_IZQUIERDA,
  ORDEN_DERECHA
};

volatile OrdenZ ordenZ = ORDEN_STOP;
volatile OrdenZ ordenAplicada = ORDEN_STOP;
volatile OrdenZ ordenPendiente = ORDEN_STOP;


// ======================================================
// ORDEN INCLINACION
// ======================================================

enum OrdenInc : uint8_t
{
  INC_STOP,
  INC_ARRIBA,
  INC_ABAJO
};

volatile OrdenInc ordenIncLDR = INC_STOP;
volatile OrdenInc ordenIncConfirmada = INC_STOP;
volatile OrdenInc ordenIncMotor = INC_STOP;

OrdenInc candidatoInc = INC_STOP;

uint8_t contadorConfirmacionInc = 0;


// ======================================================
// ESTADOS MOTOR Z
// ======================================================

enum EstadoMotorZ : uint8_t
{
  Z_CONTROL_LDR,
  Z_PAUSA_CAMBIO_LDR,

  Z_PAUSA_FIN3,
  Z_PAUSA_FIN4,

  Z_FORZADO_HACIA_FIN3,
  Z_FORZADO_HACIA_FIN4,

  Z_PAUSA_FORZADO_FIN3,
  Z_PAUSA_FORZADO_FIN4,

  Z_BUSQUEDA_PAUSA_INICIO,
  Z_BUSQUEDA_IR_FIN3,
  Z_BUSQUEDA_PAUSA_FIN3,
  Z_BUSQUEDA_BARRIDO_FIN4,
  Z_BUSQUEDA_PAUSA_FIN4,
  Z_BUSQUEDA_VOLVER_MAXIMO,
  Z_BUSQUEDA_TERMINADA
};

volatile EstadoMotorZ estadoMotorZ = Z_CONTROL_LDR;


// ======================================================
// VARIABLES MOTOR Z
// ======================================================

volatile uint16_t contadorStepZ = 0;
volatile uint16_t contadorEsperaZ = 0;
volatile uint16_t contadorCambioZ = 0;

volatile uint8_t periodoActualZ = PERIODO_INICIAL_Z;
volatile uint8_t contadorAcelZ = 0;

volatile bool stepAltoZ = false;

volatile uint8_t filtroFin3 = 0;
volatile uint8_t filtroFin4 = 0;


// ======================================================
// VARIABLES MOTOR INCLINACION
// ======================================================

volatile uint16_t contadorStepInc = 0;

volatile uint8_t periodoActualInc = PERIODO_INICIAL_INC;
volatile uint8_t contadorAcelInc = 0;

volatile bool stepAltoInc = false;

volatile uint16_t contadorEstabilidadZ = 0;


// ======================================================
// BUSQUEDA GLOBAL Z
// ======================================================

volatile bool solicitarBusquedaGlobal = false;

volatile uint32_t pasosBarrido = 0;
volatile uint32_t pasoMejorPosicion = 0;
volatile uint32_t pasosTotalesBarrido = 0;

volatile uint32_t pasosRegreso = 0;
volatile uint32_t pasosRegresoObjetivo = 0;

volatile uint32_t luzMaxima = 0;


// ======================================================
// VARIABLES LDR
// ======================================================

volatile uint8_t muestrasPendientes = 0;

uint32_t sumaLDR1 = 0;
uint32_t sumaLDR2 = 0;
uint32_t sumaLDR3 = 0;
uint32_t sumaLDR4 = 0;

uint8_t contadorMuestras = 0;

uint16_t L1 = 0;
uint16_t L2 = 0;
uint16_t L3 = 0;
uint16_t L4 = 0;

float errorZ = 0.0;
float errorInc = 0.0;

bool corrigiendoZ = false;
bool corrigiendoInc = false;

uint8_t contadorSerial = 0;


// ======================================================
// RAMPA Z
// ======================================================

void reiniciarRampaZ()
{
  periodoActualZ = PERIODO_INICIAL_Z;
  contadorAcelZ = 0;
  contadorStepZ = 0;
  stepAltoZ = false;
}


void actualizarRampaZ()
{
  contadorAcelZ++;

  if (contadorAcelZ >= PASOS_ACEL_Z)
  {
    contadorAcelZ = 0;

    if (periodoActualZ > PERIODO_FINAL_Z)
    {
      periodoActualZ--;
    }
  }
}


// ======================================================
// RAMPA INCLINACION
// ======================================================

void reiniciarRampaInc()
{
  periodoActualInc = PERIODO_INICIAL_INC;
  contadorAcelInc = 0;
  contadorStepInc = 0;
  stepAltoInc = false;
}


void actualizarRampaInc()
{
  contadorAcelInc++;

  if (contadorAcelInc >= PASOS_ACEL_INC)
  {
    contadorAcelInc = 0;

    if (periodoActualInc > PERIODO_FINAL_INC)
    {
      periodoActualInc--;
    }
  }
}


// ======================================================
// MOTOR Z
// ======================================================

void detenerMotorZ()
{
  digitalWrite(STEP_Z, LOW);

  digitalWrite(EN_Z, LOW);

  stepAltoZ = false;
  contadorStepZ = 0;
}


void iniciarMovimientoZ(bool direccion)
{
  digitalWrite(DIR_Z, direccion);
  digitalWrite(EN_Z, LOW);

  reiniciarRampaZ();
}


bool generarPasoZ()
{
  contadorStepZ++;

  if (contadorStepZ < periodoActualZ)
  {
    return false;
  }

  contadorStepZ = 0;

  if (!stepAltoZ)
  {
    digitalWrite(STEP_Z, HIGH);

    stepAltoZ = true;

    actualizarRampaZ();

    return true;
  }
  else
  {
    digitalWrite(STEP_Z, LOW);

    stepAltoZ = false;

    return false;
  }
}


// ======================================================
// MOTOR INCLINACION
// ======================================================

void detenerMotorInc()
{
  digitalWrite(STEP_INC, LOW);

  stepAltoInc = false;
  contadorStepInc = 0;

  ordenIncMotor = INC_STOP;
}


void iniciarMovimientoInc(OrdenInc direccion)
{
  if (direccion == INC_ARRIBA)
  {
    digitalWrite(DIR_INC, DIR_INC_ARRIBA);
  }
  else if (direccion == INC_ABAJO)
  {
    digitalWrite(DIR_INC, DIR_INC_ABAJO);
  }

  reiniciarRampaInc();

  ordenIncMotor = direccion;
}


bool generarPasoInc()
{
  contadorStepInc++;

  if (contadorStepInc < periodoActualInc)
  {
    return false;
  }

  contadorStepInc = 0;

  if (!stepAltoInc)
  {
    digitalWrite(STEP_INC, HIGH);

    stepAltoInc = true;

    actualizarRampaInc();

    return true;
  }
  else
  {
    digitalWrite(STEP_INC, LOW);

    stepAltoInc = false;

    return false;
  }
}


// ======================================================
// FINALES Z
// ======================================================

bool detectarFin3()
{
  if (digitalRead(FIN_3) == HIGH)
  {
    if (filtroFin3 < FILTRO_FIN_MS)
    {
      filtroFin3++;
    }
  }
  else
  {
    filtroFin3 = 0;
  }

  return filtroFin3 >= FILTRO_FIN_MS;
}


bool detectarFin4()
{
  if (digitalRead(FIN_4) == HIGH)
  {
    if (filtroFin4 < FILTRO_FIN_MS)
    {
      filtroFin4++;
    }
  }
  else
  {
    filtroFin4 = 0;
  }

  return filtroFin4 >= FILTRO_FIN_MS;
}


// ======================================================
// BUSQUEDA ACTIVA
// ======================================================

bool busquedaActivaZ()
{
  return
    estadoMotorZ == Z_BUSQUEDA_PAUSA_INICIO ||
    estadoMotorZ == Z_BUSQUEDA_IR_FIN3 ||
    estadoMotorZ == Z_BUSQUEDA_PAUSA_FIN3 ||
    estadoMotorZ == Z_BUSQUEDA_BARRIDO_FIN4 ||
    estadoMotorZ == Z_BUSQUEDA_PAUSA_FIN4 ||
    estadoMotorZ == Z_BUSQUEDA_VOLVER_MAXIMO ||
    estadoMotorZ == Z_BUSQUEDA_TERMINADA;
}


// ======================================================
// Z LISTO PARA INCLINACION
// ======================================================

bool zListoParaInclinacion()
{
  if (solicitarBusquedaGlobal)
  {
    return false;
  }

  if (busquedaActivaZ())
  {
    return false;
  }

  if (estadoMotorZ != Z_CONTROL_LDR)
  {
    return false;
  }

  if (ordenZ != ORDEN_STOP)
  {
    return false;
  }

  if (ordenAplicada != ORDEN_STOP)
  {
    return false;
  }

  return true;
}


// ======================================================
// CAMBIO LDR Z
// ======================================================

void comenzarPausaCambio()
{
  detenerMotorZ();

  ordenPendiente = ordenZ;

  contadorCambioZ = 0;

  estadoMotorZ = Z_PAUSA_CAMBIO_LDR;
}


// ======================================================
// INICIAR BUSQUEDA GLOBAL
// ======================================================

void iniciarBusquedaGlobal()
{
  detenerMotorZ();
  detenerMotorInc();

  solicitarBusquedaGlobal = false;

  ordenAplicada = ORDEN_STOP;
  ordenPendiente = ORDEN_STOP;

  ordenIncConfirmada = INC_STOP;

  contadorEstabilidadZ = 0;

  pasosBarrido = 0;
  pasoMejorPosicion = 0;
  pasosTotalesBarrido = 0;

  pasosRegreso = 0;
  pasosRegresoObjetivo = 0;

  luzMaxima = 0;

  contadorCambioZ = 0;

  filtroFin3 = 0;
  filtroFin4 = 0;

  estadoMotorZ = Z_BUSQUEDA_PAUSA_INICIO;
}


// ======================================================
// CONTROL MOTOR Z
// ======================================================

void controlarMotorZ()
{
  if (solicitarBusquedaGlobal &&
      !busquedaActivaZ())
  {
    iniciarBusquedaGlobal();
    return;
  }


  switch (estadoMotorZ)
  {
    case Z_CONTROL_LDR:

      if (ordenZ != ordenAplicada)
      {
        comenzarPausaCambio();
        return;
      }

      if (ordenAplicada == ORDEN_STOP)
      {
        detenerMotorZ();
        return;
      }

      if (ordenAplicada == ORDEN_IZQUIERDA)
      {
        digitalWrite(DIR_Z, DIR_IZQUIERDA);
        digitalWrite(EN_Z, LOW);

        if (detectarFin3())
        {
          detenerMotorZ();

          filtroFin3 = 0;
          filtroFin4 = 0;

          contadorEsperaZ = 0;

          estadoMotorZ = Z_PAUSA_FIN3;

          return;
        }

        generarPasoZ();
      }

      else
      {
        digitalWrite(DIR_Z, DIR_DERECHA);
        digitalWrite(EN_Z, LOW);

        if (detectarFin4())
        {
          detenerMotorZ();

          filtroFin3 = 0;
          filtroFin4 = 0;

          contadorEsperaZ = 0;

          estadoMotorZ = Z_PAUSA_FIN4;

          return;
        }

        generarPasoZ();
      }

      break;


    case Z_PAUSA_CAMBIO_LDR:

      detenerMotorZ();

      if (solicitarBusquedaGlobal)
      {
        iniciarBusquedaGlobal();
        return;
      }

      if (ordenZ != ordenPendiente)
      {
        ordenPendiente = ordenZ;
        contadorCambioZ = 0;
      }

      contadorCambioZ++;

      if (contadorCambioZ >= PAUSA_CAMBIO_MS)
      {
        contadorCambioZ = 0;

        ordenAplicada = ordenPendiente;

        filtroFin3 = 0;
        filtroFin4 = 0;

        reiniciarRampaZ();

        estadoMotorZ = Z_CONTROL_LDR;
      }

      break;


    case Z_PAUSA_FIN3:

      detenerMotorZ();

      contadorEsperaZ++;

      if (contadorEsperaZ >= ESPERA_FIN_MS)
      {
        contadorEsperaZ = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        iniciarMovimientoZ(DIR_DERECHA);

        estadoMotorZ = Z_FORZADO_HACIA_FIN4;
      }

      break;


    case Z_PAUSA_FIN4:

      detenerMotorZ();

      contadorEsperaZ++;

      if (contadorEsperaZ >= ESPERA_FIN_MS)
      {
        contadorEsperaZ = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        iniciarMovimientoZ(DIR_IZQUIERDA);

        estadoMotorZ = Z_FORZADO_HACIA_FIN3;
      }

      break;


    case Z_FORZADO_HACIA_FIN3:

      if (ordenZ == ORDEN_STOP &&
          !solicitarBusquedaGlobal)
      {
        detenerMotorZ();

        ordenAplicada = ORDEN_STOP;
        ordenPendiente = ORDEN_STOP;

        contadorCambioZ = 0;

        estadoMotorZ = Z_PAUSA_CAMBIO_LDR;

        return;
      }

      digitalWrite(DIR_Z, DIR_IZQUIERDA);
      digitalWrite(EN_Z, LOW);

      if (detectarFin3())
      {
        detenerMotorZ();

        contadorEsperaZ = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        estadoMotorZ = Z_PAUSA_FORZADO_FIN3;

        return;
      }

      generarPasoZ();

      break;


    case Z_FORZADO_HACIA_FIN4:

      if (ordenZ == ORDEN_STOP &&
          !solicitarBusquedaGlobal)
      {
        detenerMotorZ();

        ordenAplicada = ORDEN_STOP;
        ordenPendiente = ORDEN_STOP;

        contadorCambioZ = 0;

        estadoMotorZ = Z_PAUSA_CAMBIO_LDR;

        return;
      }

      digitalWrite(DIR_Z, DIR_DERECHA);
      digitalWrite(EN_Z, LOW);

      if (detectarFin4())
      {
        detenerMotorZ();

        contadorEsperaZ = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        estadoMotorZ = Z_PAUSA_FORZADO_FIN4;

        return;
      }

      generarPasoZ();

      break;


    case Z_PAUSA_FORZADO_FIN3:

      detenerMotorZ();

      contadorEsperaZ++;

      if (contadorEsperaZ >= ESPERA_FIN_MS)
      {
        contadorEsperaZ = 0;

        ordenAplicada = ORDEN_STOP;

        estadoMotorZ = Z_CONTROL_LDR;
      }

      break;


    case Z_PAUSA_FORZADO_FIN4:

      detenerMotorZ();

      contadorEsperaZ++;

      if (contadorEsperaZ >= ESPERA_FIN_MS)
      {
        contadorEsperaZ = 0;

        ordenAplicada = ORDEN_STOP;

        estadoMotorZ = Z_CONTROL_LDR;
      }

      break;


    case Z_BUSQUEDA_PAUSA_INICIO:

      detenerMotorZ();

      contadorCambioZ++;

      if (contadorCambioZ >= PAUSA_BUSQUEDA_MS)
      {
        contadorCambioZ = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        iniciarMovimientoZ(DIR_IZQUIERDA);

        estadoMotorZ = Z_BUSQUEDA_IR_FIN3;
      }

      break;


    case Z_BUSQUEDA_IR_FIN3:

      digitalWrite(DIR_Z, DIR_IZQUIERDA);
      digitalWrite(EN_Z, LOW);

      if (detectarFin3())
      {
        detenerMotorZ();

        filtroFin3 = 0;
        filtroFin4 = 0;

        contadorCambioZ = 0;

        estadoMotorZ = Z_BUSQUEDA_PAUSA_FIN3;

        return;
      }

      generarPasoZ();

      break;


    case Z_BUSQUEDA_PAUSA_FIN3:

      detenerMotorZ();

      contadorCambioZ++;

      if (contadorCambioZ >= PAUSA_BUSQUEDA_MS)
      {
        contadorCambioZ = 0;

        pasosBarrido = 0;
        pasoMejorPosicion = 0;
        luzMaxima = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        iniciarMovimientoZ(DIR_DERECHA);

        estadoMotorZ = Z_BUSQUEDA_BARRIDO_FIN4;
      }

      break;


    case Z_BUSQUEDA_BARRIDO_FIN4:

      digitalWrite(DIR_Z, DIR_DERECHA);
      digitalWrite(EN_Z, LOW);

      if (detectarFin4())
      {
        detenerMotorZ();

        pasosTotalesBarrido = pasosBarrido;

        if (pasosTotalesBarrido >= pasoMejorPosicion)
        {
          pasosRegresoObjetivo =
            pasosTotalesBarrido - pasoMejorPosicion;
        }
        else
        {
          pasosRegresoObjetivo = 0;
        }

        pasosRegreso = 0;

        filtroFin3 = 0;
        filtroFin4 = 0;

        contadorCambioZ = 0;

        estadoMotorZ = Z_BUSQUEDA_PAUSA_FIN4;

        return;
      }

      if (generarPasoZ())
      {
        pasosBarrido++;
      }

      break;


    case Z_BUSQUEDA_PAUSA_FIN4:

      detenerMotorZ();

      contadorCambioZ++;

      if (contadorCambioZ >= PAUSA_BUSQUEDA_MS)
      {
        contadorCambioZ = 0;

        if (pasosRegresoObjetivo == 0)
        {
          estadoMotorZ = Z_BUSQUEDA_TERMINADA;
        }
        else
        {
          iniciarMovimientoZ(DIR_IZQUIERDA);

          estadoMotorZ = Z_BUSQUEDA_VOLVER_MAXIMO;
        }
      }

      break;


    case Z_BUSQUEDA_VOLVER_MAXIMO:

      digitalWrite(DIR_Z, DIR_IZQUIERDA);
      digitalWrite(EN_Z, LOW);

      if (detectarFin3())
      {
        detenerMotorZ();

        estadoMotorZ = Z_BUSQUEDA_TERMINADA;

        return;
      }

      if (generarPasoZ())
      {
        pasosRegreso++;

        if (pasosRegreso >= pasosRegresoObjetivo)
        {
          detenerMotorZ();

          estadoMotorZ = Z_BUSQUEDA_TERMINADA;
        }
      }

      break;


    case Z_BUSQUEDA_TERMINADA:

      detenerMotorZ();

      solicitarBusquedaGlobal = false;

      corrigiendoZ = false;

      ordenZ = ORDEN_STOP;
      ordenAplicada = ORDEN_STOP;
      ordenPendiente = ORDEN_STOP;

      contadorCambioZ = 0;

      estadoMotorZ = Z_PAUSA_CAMBIO_LDR;

      break;
  }
}


// ======================================================
// CONTROL MOTOR INCLINACION
// ======================================================

void controlarMotorInclinacion()
{
  if (!zListoParaInclinacion())
  {
    detenerMotorInc();

    contadorEstabilidadZ = 0;

    return;
  }

  if (contadorEstabilidadZ < ESTABILIZACION_Z_MS)
  {
    contadorEstabilidadZ++;

    detenerMotorInc();

    return;
  }

  if (ordenIncConfirmada == INC_STOP)
  {
    detenerMotorInc();

    return;
  }

  if (ordenIncConfirmada == INC_ARRIBA)
  {
    if (digitalRead(FIN_2) == HIGH)
    {
      detenerMotorInc();

      return;
    }

    if (ordenIncMotor != INC_ARRIBA)
    {
      iniciarMovimientoInc(INC_ARRIBA);
    }

    digitalWrite(DIR_INC, DIR_INC_ARRIBA);

    generarPasoInc();

    return;
  }

  if (ordenIncConfirmada == INC_ABAJO)
  {
    if (digitalRead(FIN_1) == HIGH)
    {
      detenerMotorInc();

      return;
    }

    if (ordenIncMotor != INC_ABAJO)
    {
      iniciarMovimientoInc(INC_ABAJO);
    }

    digitalWrite(DIR_INC, DIR_INC_ABAJO);

    generarPasoInc();

    return;
  }
}


// ======================================================
// TIMER 1 - 1 ms
// ======================================================

ISR(TIMER1_COMPA_vect)
{
  controlarMotorZ();

  controlarMotorInclinacion();
}


void configurarTimer1()
{
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;

  OCR1A = 249;

  TCCR1B |= (1 << WGM12);
  TCCR1B |= (1 << CS11);
  TCCR1B |= (1 << CS10);

  TIMSK1 |= (1 << OCIE1A);
}


// ======================================================
// ERROR NORMALIZADO
// ======================================================

float calcularError(float a, float b)
{
  float suma = a + b;

  if (suma <= 0.0)
  {
    return 0.0;
  }

  return (a - b) / suma;
}


// ======================================================
// CONTROL LDR Z
// ======================================================

void controlarLDRZ()
{
  float errorAbs = fabs(errorZ);

  if (!corrigiendoZ)
  {
    if (errorAbs >= UMBRAL_ARRANQUE)
    {
      corrigiendoZ = true;
    }
    else
    {
      ordenZ = ORDEN_STOP;
      return;
    }
  }

  else
  {
    if (errorAbs <= UMBRAL_PARADA)
    {
      corrigiendoZ = false;

      ordenZ = ORDEN_STOP;

      return;
    }
  }

  if (errorZ > 0.0)
  {
    ordenZ = ORDEN_IZQUIERDA;
  }
  else
  {
    ordenZ = ORDEN_DERECHA;
  }
}


// ======================================================
// CONTROL LDR INCLINACION
// ======================================================

void controlarLDRInclinacion()
{
  float errorAbs = fabs(errorInc);

  if (!corrigiendoInc)
  {
    if (errorAbs >= UMBRAL_ARRANQUE)
    {
      corrigiendoInc = true;
    }
    else
    {
      ordenIncLDR = INC_STOP;

      return;
    }
  }

  else
  {
    if (errorAbs <= UMBRAL_PARADA)
    {
      corrigiendoInc = false;

      ordenIncLDR = INC_STOP;

      return;
    }
  }

  if (errorInc > 0.0)
  {
    ordenIncLDR = INC_ARRIBA;
  }
  else
  {
    ordenIncLDR = INC_ABAJO;
  }
}


// ======================================================
// CONFIRMACION DE INCLINACION
// ======================================================

void confirmarOrdenInclinacion()
{
  if (ordenZ != ORDEN_STOP ||
      solicitarBusquedaGlobal ||
      busquedaActivaZ())
  {
    candidatoInc = INC_STOP;

    contadorConfirmacionInc = 0;

    ordenIncConfirmada = INC_STOP;

    return;
  }

  if (ordenIncLDR == INC_STOP)
  {
    candidatoInc = INC_STOP;

    contadorConfirmacionInc = 0;

    ordenIncConfirmada = INC_STOP;

    return;
  }

  if (ordenIncLDR != candidatoInc)
  {
    candidatoInc = ordenIncLDR;

    contadorConfirmacionInc = 1;

    ordenIncConfirmada = INC_STOP;

    return;
  }

  if (contadorConfirmacionInc < CONFIRMACIONES_INC)
  {
    contadorConfirmacionInc++;
  }

  if (contadorConfirmacionInc >= CONFIRMACIONES_INC)
  {
    ordenIncConfirmada = candidatoInc;
  }
}


// ======================================================
// PROCESAR PROMEDIO
// ======================================================

void procesarPromedio()
{
  L1 = sumaLDR1 / NUM_MUESTRAS;
  L2 = sumaLDR2 / NUM_MUESTRAS;
  L3 = sumaLDR3 / NUM_MUESTRAS;
  L4 = sumaLDR4 / NUM_MUESTRAS;

  errorZ = calcularError(L3, L4);

  errorInc = calcularError(L2, L4);

  uint16_t luzZ = L3 + L4;

  uint32_t luzTotal =
    (uint32_t)L1 +
    L2 +
    L3 +
    L4;

  if (estadoMotorZ == Z_BUSQUEDA_BARRIDO_FIN4)
  {
    noInterrupts();

    uint32_t posicionActual = pasosBarrido;

    interrupts();

    if (luzTotal > luzMaxima)
    {
      luzMaxima = luzTotal;

      pasoMejorPosicion = posicionActual;
    }
  }

  bool busquedaActiva = busquedaActivaZ();

  if (!busquedaActiva)
  {
    if (luzZ < LUZ_MINIMA &&
        fabs(errorZ) <= UMBRAL_PARADA)
    {
      corrigiendoZ = false;

      ordenZ = ORDEN_STOP;

      solicitarBusquedaGlobal = true;
    }

    else
    {
      solicitarBusquedaGlobal = false;

      controlarLDRZ();
    }
  }

  controlarLDRInclinacion();

  confirmarOrdenInclinacion();


  // ==================================================
  // SERIAL
  // ==================================================

  contadorSerial++;

  if (contadorSerial >= 5)
  {
    contadorSerial = 0;

    Serial.print("L1:");
    Serial.print(L1);

    Serial.print(" L2:");
    Serial.print(L2);

    Serial.print(" L3:");
    Serial.print(L3);

    Serial.print(" L4:");
    Serial.print(L4);

    Serial.print(" | eZ:");
    Serial.print(errorZ, 4);

    Serial.print(" Z:");

    if (busquedaActiva)
    {
      Serial.print("BUSQUEDA");
    }

    else if (ordenZ == ORDEN_STOP)
    {
      Serial.print("STOP");
    }

    else if (ordenZ == ORDEN_IZQUIERDA)
    {
      Serial.print("IZQUIERDA");
    }

    else
    {
      Serial.print("DERECHA");
    }

    Serial.print(" | eINC:");
    Serial.print(errorInc, 4);

    Serial.print(" INC_REQ:");

    if (ordenIncLDR == INC_STOP)
    {
      Serial.print("STOP");
    }
    else if (ordenIncLDR == INC_ARRIBA)
    {
      Serial.print("ARRIBA");
    }
    else
    {
      Serial.print("ABAJO");
    }

    Serial.print(" INC_OK:");

    if (ordenIncConfirmada == INC_STOP)
    {
      Serial.print("STOP");
    }
    else if (ordenIncConfirmada == INC_ARRIBA)
    {
      Serial.print("ARRIBA");
    }
    else
    {
      Serial.print("ABAJO");
    }

    Serial.print(" MOTOR:");

    if (ordenIncMotor == INC_STOP)
    {
      Serial.print("STOP");
    }
    else if (ordenIncMotor == INC_ARRIBA)
    {
      Serial.print("ARRIBA");
    }
    else
    {
      Serial.print("ABAJO");
    }

    Serial.print(" F1:");
    Serial.print(digitalRead(FIN_1));

    Serial.print(" F2:");
    Serial.println(digitalRead(FIN_2));
  }

  sumaLDR1 = 0;
  sumaLDR2 = 0;
  sumaLDR3 = 0;
  sumaLDR4 = 0;

  contadorMuestras = 0;
}


// ======================================================
// MUESTREO
// ======================================================

void tomarMuestra()
{
  sumaLDR1 += analogRead(LDR1_PIN);
  sumaLDR2 += analogRead(LDR2_PIN);
  sumaLDR3 += analogRead(LDR3_PIN);
  sumaLDR4 += analogRead(LDR4_PIN);

  contadorMuestras++;

  if (contadorMuestras >= NUM_MUESTRAS)
  {
    procesarPromedio();
  }
}


// ======================================================
// TIMER 2
// ======================================================

ISR(TIMER2_COMPA_vect)
{
  if (muestrasPendientes < 250)
  {
    muestrasPendientes++;
  }
}


void configurarTimer2()
{
  TCCR2A = 0;
  TCCR2B = 0;
  TCNT2 = 0;

  TCCR2A |= (1 << WGM21);

  OCR2A = 155;

  TCCR2B |= (1 << CS22);
  TCCR2B |= (1 << CS21);
  TCCR2B |= (1 << CS20);

  TIMSK2 |= (1 << OCIE2A);
}


// ======================================================
// SETUP
// ======================================================

void setup()
{
  Serial.begin(9600);

  pinMode(STEP_Z, OUTPUT);
  pinMode(DIR_Z, OUTPUT);
  pinMode(EN_Z, OUTPUT);

  pinMode(FIN_3, INPUT_PULLUP);
  pinMode(FIN_4, INPUT_PULLUP);

  pinMode(STEP_INC, OUTPUT);
  pinMode(DIR_INC, OUTPUT);

  pinMode(FIN_1, INPUT_PULLUP);
  pinMode(FIN_2, INPUT_PULLUP);

  pinMode(LDR1_PIN, INPUT);
  pinMode(LDR2_PIN, INPUT);
  pinMode(LDR3_PIN, INPUT);
  pinMode(LDR4_PIN, INPUT);

  digitalWrite(STEP_Z, LOW);

  digitalWrite(EN_Z, LOW);

  digitalWrite(STEP_INC, LOW);

  noInterrupts();

  configurarTimer1();
  configurarTimer2();

  interrupts();

  Serial.println("TRACKER 2 EJES - PRIORIDAD Z");
}


// ======================================================
// LOOP
// ======================================================

void loop()
{
  bool realizarMuestra = false;

  noInterrupts();

  if (muestrasPendientes > 0)
  {
    muestrasPendientes--;

    realizarMuestra = true;
  }

  interrupts();

  if (realizarMuestra)
  {
    tomarMuestra();
  }
}