/*-------------------------------------------------------------------------------------------------------------------------
Nodo Concentrador - Sistema de Monitorizacion de Salud Estructural V1.9 (Fase 5)
Autor original: Geovanny Cullquicondo

Descripcion:
  - Timer3 genera una base de 1 ms; cada PERIODO_SYNC_MS ms emite un pulso (PULSOS_POR_SEG).
  - En cada pulso, la ISR SOLO: incrementa el timestamp, sube el pulso INT_SINC_1
    y levanta una bandera. No transmite ni usa delays dentro de la ISR.
  - El bucle principal envia la trama de tiempo por RS485 (UART2 + MAX485) y baja el pulso.

Fase 5:
  - Cada pulso es el reloj de muestreo de los nodos (1 terna del ADXL355 por pulso).
    PULSOS_POR_SEG debe ser IGUAL al PULSOS_POR_SEG del firmware de los nodos (125).
  - Tren finito: NUM_PULSOS_TREN pulsos y se detiene, sin apagar el Concentrador. Los nodos, al dejar
    de recibir pulsos, graban el sector parcial y el sector de diagnostico, y encienden D1 fijo.
  - Al terminar el tren, D5 (RA1) parpadea lento (250 ms): ya se puede esperar a que los nodos
    terminen (D1 fijo) y apagar todo.

Trama de tiempo (8 bytes):
  [0x3A][0xFF broadcast][0x54 'T'][TS byte3 MSB][TS byte2][TS byte1][TS byte0 LSB][Checksum]
  Checksum = suma de los 7 bytes anteriores, truncada a 8 bits.

Hardware:
  dsPIC33EP256MC202, Fosc = 80 MHz (FRC+PLL), Fcy = 40 MHz
  RB15 = U2RX (RP47), RB4 = U2TX (RP36), RB11 = DE/RE del MAX485
  D5 (RA1)  -> Cambia en cada pulso (a 125 pps se ve fijo); parpadeo lento = tren terminado.
  D2 (RA3)  -> Cambia cada vez que se envia una trama RS485.
  INT_SINC_1 (RA0) -> Pulso fisico de sincronismo.

Proyecto MikroC:
  - Edit Project: Oscillator Frequency = 80.000000 MHz (afecta Delay_ms / Delay_us).
  - Agregar rs485.c al proyecto (Source Files). NO usar #include "rs485.c".
---------------------------------------------------------------------------------------------------------------------------*/

// 0 = funcionamiento normal
// 1 = depuracion con osciloscopio: una trama cada ~1 ms
// 2 = depuracion con multimetro: DE fijo en alto y 0x00 continuo
// 3 = prueba de hardware sin UART: RB4 alterna cada 500 ms con DE fijo en alto

#define MODO_PRUEBA_CONTINUA   0

// Ajuste fino del oscilador interno (FRC): -32 a +31, cada paso = 0.375 %.
// Positivo = mas rapido. Se calcula midiendo el periodo del UART (ver instrucciones).
#define OSC_TUN                0

// Baud del bus RS485. Debe ser IGUAL en el Concentrador y en los nodos.
#define BAUD_RS485             500000

////////////////////////////////////////////////////         Pines         /////////////////////////////////////////////////

sbit RP1 at LATA4_bit;
sbit RP1_Direction at TRISA4_bit;
sbit MSRS485 at LATB11_bit;
sbit MSRS485_Direction at TRISB11_bit;

sbit INT_SINC_1 at LATA0_bit;
sbit INT_SINC_1_Direction at TRISA0_bit;

sbit INT_SINC at LATA1_bit;
sbit INT_SINC_Direction at TRISA1_bit;

sbit INT_SINC_2 at LATA3_bit;
sbit INT_SINC_2_Direction at TRISA3_bit;

//////////////////////////////////////////////  Constantes  /////////////////////////////////////////////////////////////////

// Tasa de pulsos = tasa de muestreo de los nodos. Debe dividir 1000
// (1, 2, 4, 5, 8, 10, 20, 25, 40, 50, 100, 125, 200, 250, 500). Debe coincidir con los nodos.
#define PULSOS_POR_SEG        125

// 0 = pulsos continuos. N > 0 = emite exactamente N pulsos y se detiene (el Concentrador sigue encendido).
// Duracion = N / PULSOS_POR_SEG segundos. Valores de referencia a 125 pulsos/s:
//     2 min =  15000      5 min =  37500      15 min = 112500UL      30 min = 225000UL
// OJO: los valores mayores a 32767 llevan sufijo UL.
#define NUM_PULSOS_TREN       112500UL

// Espera antes de iniciar un tren finito, para que los nodos terminen SD_Init, el ADXL355 y queden listos.
#define RETARDO_INICIO_S      10

#define PERIODO_SYNC_MS       (1000 / PULSOS_POR_SEG)
#define TICK_TIMER3_MS        1        // Timer3 interrumpe cada 1 ms (exacto: ver ConfiguracionPrincipal)
#if PULSOS_POR_SEG <= 100
#define ANCHO_PULSO_SYNC_US   1000     // Tiempo en alto del pulso, contado despues de enviar la trama
#else
#define ANCHO_PULSO_SYNC_US   100
#endif

//////////////////////////////////////////////  Variables globales  /////////////////////////////////////////////////////////

// Reloj maestro de la red (contador de pulsos desde el arranque). Se modifica en ISR.
volatile unsigned long timestamp_global;
volatile unsigned long pulsosEmitidos;     // pulsos emitidos en el tren actual
volatile unsigned short banSyncPendiente;

// SPI / RPi (logica original, sin cambios)
unsigned short banLec, banEsc;
unsigned char *ptrnumBytesSPI;
unsigned char tramaSolicitudSPI[10];
unsigned char tramaSolicitudNodo[10];
unsigned short banInicio;
unsigned short banRespuestaPi;
unsigned short banSPI0, banSPI1, banSPI2, banSPI7, banSPI8, banSPIA;
unsigned short bufferSPI;

// RS485 (recepcion original, provisional)
unsigned short banRSI, banRSC;
volatile unsigned char byteRS485;
unsigned int i_rs485;
unsigned char tramaCabeceraRS485[10];
unsigned char inputPyloadRS485[2600];
unsigned char outputPyloadRS485[15];
unsigned short direccionRS485;
unsigned short funcionRS485;
unsigned short subFuncionRS485;
unsigned int numDatosRS485;
unsigned char *ptrnumDatosRS485;

unsigned short banInicioMuestreo;

/////////////////////////////////////////////////////////  Declaracion de funciones  ///////////////////////////////////////////
void ConfiguracionPrincipal();
void InterrupcionP1(unsigned short funcionSPI, unsigned short subFuncionSPI, unsigned int numBytesSPI);
void CambiarEstadoBandera(unsigned short bandera, unsigned short estado);

// Funciones definidas en rs485.c (archivo separado del proyecto)
extern void EnviarTramaRS485(unsigned short puerto, unsigned short direccion, unsigned short funcion, unsigned int numDatos, unsigned char *payload);
extern void EnviarTramaTiempoRS485(unsigned short puerto, unsigned long timestamp);

//////////////////////////////////////////////////////////////      Main      ////////////////////////////////////////////////

void main() {
     unsigned long tsEnvio;
     unsigned short kInicio;

     ConfiguracionPrincipal();

     timestamp_global = 0;
     pulsosEmitidos = 0;
     banSyncPendiente = 0;

     banSPI0 = 0; banSPI1 = 0; banSPI2 = 0; banSPI7 = 0; banSPI8 = 0; banSPIA = 0;
     banRespuestaPi = 0;

     banRSI = 0; banRSC = 0; byteRS485 = 0; i_rs485 = 0;
     funcionRS485 = 0; subFuncionRS485 = 0; numDatosRS485 = 0;
     ptrnumDatosRS485 = (unsigned char *) &numDatosRS485;

     banInicioMuestreo = 0;

     RP1 = 0;
     INT_SINC = 1;      // D5 encendido
     INT_SINC_1 = 0;    // Pulso fisico apagado
     INT_SINC_2 = 1;    // D2 encendido

     MSRS485 = 1;       // MAX485 en transmision permanente: el bus reposa manejado en nivel alto
                        // (el Concentrador es el unico transmisor; ver RS485_MANTENER_DE_ALTO en rs485.c)

     SPI1BUF = 0x00;

     // Todo configurado: ahora si se habilitan las interrupciones globales y se arranca la base de tiempo.
     INTCON2.GIE = 1;

#if MODO_PRUEBA_CONTINUA == 3
     // ---- Modo 3: SIN UART. RB4 como pin normal que alterna cada 500 ms, DE fijo en alto ----
     RPOR1bits.RP36R = 0;       // Desconecta U2TX del pin
     TRISBbits.TRISB4 = 0;
     MSRS485 = 1;
     while(1){
          asm CLRWDT;
          LATBbits.LATB4 = 1;
          Delay_ms(500);
          LATBbits.LATB4 = 0;
          Delay_ms(500);
     }
#elif MODO_PRUEBA_CONTINUA == 2
     // ---- Modo 2: DE fijo en alto y bytes 0x00 sin parar. Se mide con multimetro ----
     MSRS485 = 1;
     while(1){
          asm CLRWDT;
          UART2_Write(0x00);
     }
#elif MODO_PRUEBA_CONTINUA == 1
     // ---- Modo 1: una trama de tiempo cada ~1 ms, para ver DE / DI / A-B en el osciloscopio ----
     while(1){
          asm CLRWDT;
          tsEnvio = timestamp_global;
          timestamp_global++;
          EnviarTramaTiempoRS485(2, tsEnvio);
          INT_SINC_2 = ~INT_SINC_2;
          Delay_ms(1);
     }
#else
#if NUM_PULSOS_TREN > 0
     // Tren finito: espera para que los nodos queden listos (D5 parpadea rapido durante la espera)
     for (kInicio = 0; kInicio < (RETARDO_INICIO_S * 4); kInicio++){
          asm CLRWDT;
          INT_SINC = ~INT_SINC;
          Delay_ms(250);
     }
#endif
     T3CON.TON = 1;     // Inicia temporizador de sincronismo

     while(1){
          asm CLRWDT;

          if (banSyncPendiente){
               banSyncPendiente = 0;

               // Lectura atomica del timestamp de 32 bits (el dsPIC es de 16 bits)
               T3IE_bit = 0;
               tsEnvio = timestamp_global;
               T3IE_bit = 1;

               // La ISR ya subio INT_SINC_1; la trama sale inmediatamente despues del flanco.
               EnviarTramaTiempoRS485(2, tsEnvio);
               INT_SINC_2 = ~INT_SINC_2;           // D2: indica trama enviada

               Delay_us(ANCHO_PULSO_SYNC_US);
               INT_SINC_1 = 0;                     // Fin del pulso fisico
          }
#if NUM_PULSOS_TREN > 0
          else if (T3CON.TON == 0){                // Tren terminado: D5 parpadea lento (250 ms)
               INT_SINC = ~INT_SINC;
               Delay_ms(250);
          }
#endif
     }
#endif
}

//////////////////////////////////////////////////////////////  FUNCIONES  ////////////////////////////////////////////////////

void ConfiguracionPrincipal(){
     // Reloj: FRC 7.37 MHz / (PLLPRE+2=7) * (PLLDIV+2=152) / (PLLPOST: /2) = ~80 MHz
     CLKDIVbits.FRCDIV = 0;
     CLKDIVbits.PLLPOST = 0;
     CLKDIVbits.PLLPRE = 5;
     PLLFBDbits.PLLDIV = 150;
     OSCTUN = (OSC_TUN & 0x3F);          // Ajuste fino del FRC
     while (OSCCONbits.LOCK != 1) {};    // Espera a que el PLL enganche
     Delay_ms(100);                      // Estabilizacion antes de configurar UART

     ANSELA = 0;
     ANSELB = 0;

     INT_SINC_Direction   = 0;
     INT_SINC_1_Direction = 0;
     INT_SINC_2_Direction = 0;
     RP1_Direction = 0;
     MSRS485_Direction = 0;
     TRISBbits.TRISB4 = 0;      // TX (RB4) como salida
     TRISBbits.TRISB15 = 1;     // RX (RB15) como entrada

     // RS485 (UART2): RX = RB15 (RP47), TX = RB4 (RP36)
     RPINR19bits.U2RXR = 0x2F;
     RPOR1bits.RP36R = 0x03;
     UART2_Init_Advanced(BAUD_RS485, _UART_8BIT_NOPARITY, _UART_ONE_STOPBIT, _UART_HI_SPEED);
     U2STAbits.URXISEL = 0x00;
     IPC7bits.U2RXIP = 0x04;
     U2RXIF_bit = 0;
     U2RXIE_bit = 1;

     // SPI1 esclavo hacia la Raspberry (logica original)
     SPI1STAT.SPIEN = 1;
     SPI1_Init_Advanced(_SPI_SLAVE, _SPI_8_BIT, _SPI_PRESCALE_SEC_1, _SPI_PRESCALE_PRI_1, _SPI_SS_ENABLE, _SPI_DATA_SAMPLE_END, _SPI_CLK_IDLE_HIGH, _SPI_ACTIVE_2_IDLE);
     SPI1IF_bit = 0;
     IPC2bits.SPI1IP = 0x03;
     SPI1IE_bit = 1;

     // Timer2: reservado para timeout de recepcion RS485 (apagado en esta fase)
     T2CON = 0x30;
     T2CON.TON = 0;
     T2IE_bit = 1;
     T2IF_bit = 0;
     PR2 = 46875;
     IPC1bits.T2IP = 0x02;

     // Timer3: base de 1 ms. Fcy/64 = 625000 Hz; PR3 = 624 -> (624+1)/625000 = 1.000 ms exactos
     T3CON = 0x20;
     T3CON.TON = 0;
     TMR3 = 0;
     T3IF_bit = 0;
     PR3 = 624;
     IPC2bits.T3IP = 0x02;
     T3IE_bit = 1;

     Delay_ms(100);
}

void InterrupcionP1(unsigned short funcionSPI, unsigned short subFuncionSPI, unsigned int numBytesSPI){
     if (banRespuestaPi==1){
         ptrnumBytesSPI = (unsigned char *) &numBytesSPI;
         tramaSolicitudSPI[0] = funcionSPI;
         tramaSolicitudSPI[1] = subFuncionSPI;
         tramaSolicitudSPI[2] = *(ptrnumBytesSPI);
         tramaSolicitudSPI[3] = *(ptrnumBytesSPI+1);
         RP1 = 1;
         Delay_us(20);
         RP1 = 0;
         banRespuestaPi = 0;
     }
}

void CambiarEstadoBandera(unsigned short bandera, unsigned short estado){
     if (estado==1){
         banSPI0 = 3; banSPI1 = 3; banSPI2 = 3; banSPI7 = 3; banSPI8 = 3; banSPIA = 3;
         switch (bandera){
                case 0: banSPI0 = 1; break;
                case 1: banSPI1 = 1; break;
                case 2: banSPI2 = 1; break;
                case 7: banSPI7 = 1; break;
                case 8: banSPI8 = 1; break;
                case 0x0A: banSPIA = 1; break;
         }
     }
     if (estado==0){
         banSPI0 = 0; banSPI1 = 0; banSPI2 = 0; banSPI7 = 0; banSPI8 = 0; banSPIA = 0;
     }
}

//////////////////////////////////////////////////////////////  INTERRUPCIONES  /////////////////////////////////////////////////

void spi_1() org  IVT_ADDR_SPI1INTERRUPT {
     // Logica de la Raspberry sin cambios (provisional)
     SPI1IF_bit = 0;
     bufferSPI = SPI1BUF;
}

//*****************************************************************************************************************************
// Base de tiempo de pulsos. SIN delays y SIN transmision: solo marca el instante y avisa al main.
//*****************************************************************************************************************************
void Timer3Int() org IVT_ADDR_T3INTERRUPT{
     static unsigned int contadorSync = 0;

     T3IF_bit = 0;
     contadorSync++;

     if (contadorSync >= (PERIODO_SYNC_MS / TICK_TIMER3_MS)){
        contadorSync = 0;

#if NUM_PULSOS_TREN > 0
        if (pulsosEmitidos >= NUM_PULSOS_TREN){
           T3CON.TON = 0;             // Tren completo: se detiene la emision
           return;
        }
        pulsosEmitidos++;
#endif
        timestamp_global++;           // Contador de sincronismo (+1 por pulso)
        INT_SINC = ~INT_SINC;         // D5: cambia en cada pulso
        INT_SINC_1 = 1;               // Flanco de subida del pulso de sincronismo (instante exacto)
        banSyncPendiente = 1;         // El main envia la trama y baja el pulso
     }
}
//*****************************************************************************************************************************

void Timer2Int() org IVT_ADDR_T2INTERRUPT{
     T2IF_bit = 0;
     T2CON.TON = 0;
     TMR2 = 0;
     banRSI = 0;
     banRSC = 0;
     i_rs485 = 0;
}

void urx_2() org  IVT_ADDR_U2RXINTERRUPT {
     U2RXIF_bit = 0;                  // Limpiar al inicio: no se pierden bytes que lleguen durante la ISR
     if (U2STAbits.OERR == 1) {
         U2STAbits.OERR = 0;
     }
     while (U2STAbits.URXDA) {        // Vaciar la FIFO
         byteRS485 = U2RXREG;
     }
     // Logica de recepcion original para la Raspberry: provisional, no se usa en esta fase
}