// Frequency Monitor - Fast ADC Sampling Version with Supply Disconnected Detection
// YELLOW LED = Supply Disconnected
// RED LED    = Frequency out of 5% range
// GREEN LED  = OK

#include <stdint.h>

// ------------------- Register Definitions -------------------
#define SYSCTL_RCGCGPIO_R   (*((volatile uint32_t *)0x400FE608))
#define SYSCTL_RCGCUART_R   (*((volatile uint32_t *)0x400FE618))
#define SYSCTL_RCGCADC_R    (*((volatile uint32_t *)0x400FE638))
#define SYSCTL_RCGCTIMER_R  (*((volatile uint32_t *)0x400FE604))
#define SYSCTL_RCGC2_R      (*((volatile uint32_t *)0x400FE108))

#define GPIO_PORTA_AFSEL_R  (*((volatile uint32_t *)0x40004420))
#define GPIO_PORTA_PCTL_R   (*((volatile uint32_t *)0x4000452C))
#define GPIO_PORTA_DEN_R    (*((volatile uint32_t *)0x4000451C))

#define GPIO_PORTE_AFSEL_R  (*((volatile uint32_t *)0x40024420))
#define GPIO_PORTE_AMSEL_R  (*((volatile uint32_t *)0x40024528))
#define GPIO_PORTE_DEN_R    (*((volatile uint32_t *)0x4002451C))

#define GPIO_PORTF_DIR_R    (*((volatile uint32_t *)0x40025400))
#define GPIO_PORTF_DEN_R    (*((volatile uint32_t *)0x4002551C))
#define GPIO_PORTF_DATA_R   (*((volatile uint32_t *)0x400253FC))
#define GPIO_PORTF_LOCK_R   (*((volatile uint32_t *)0x40025520))
#define GPIO_PORTF_CR_R     (*((volatile uint32_t *)0x40025524))

#define UART0_DR_R          (*((volatile uint32_t *)0x4000C000))
#define UART0_FR_R          (*((volatile uint32_t *)0x4000C018))
#define UART0_IBRD_R        (*((volatile uint32_t *)0x4000C024))
#define UART0_FBRD_R        (*((volatile uint32_t *)0x4000C028))
#define UART0_LCRH_R        (*((volatile uint32_t *)0x4000C02C))
#define UART0_CTL_R         (*((volatile uint32_t *)0x4000C030))

#define ADC0_ACTSS_R        (*((volatile uint32_t *)0x40038000))
#define ADC0_RIS_R          (*((volatile uint32_t *)0x40038004))
#define ADC0_ISC_R          (*((volatile uint32_t *)0x4003800C))
#define ADC0_EMUX_R         (*((volatile uint32_t *)0x40038014))
#define ADC0_SSMUX3_R       (*((volatile uint32_t *)0x400380A0))
#define ADC0_SSCTL3_R       (*((volatile uint32_t *)0x400380A4))
#define ADC0_SSFIFO3_R      (*((volatile uint32_t *)0x400380A8))
#define ADC0_PSSI_R         (*((volatile uint32_t *)0x40038028))

#define TIMER0_CFG_R        (*((volatile uint32_t *)0x40030000))
#define TIMER0_TAMR_R       (*((volatile uint32_t *)0x40030004))
#define TIMER0_TAILR_R      (*((volatile uint32_t *)0x40030028))
#define TIMER0_TAPR_R       (*((volatile uint32_t *)0x40030038))
#define TIMER0_CTL_R        (*((volatile uint32_t *)0x4003000C))
#define TIMER0_TAR_R        (*((volatile uint32_t *)0x40030048))

// ------------------- Constants -------------------
#define SYSCLK 16000000UL
#define MID    2048
#define HYS    120

#define NOMINAL_FREQ     50.0f
#define FREQ_TOLERANCE   0.05f

#define FREQ_FILTER_SIZE 5

#define P2P_THRESHOLD 200   // Detect signal loss

// ------------------- Delay -------------------
void delay_cycles(volatile uint32_t d){
    while(d--) __asm__("nop");
}

// ------------------- UART -------------------
void UART_SendChar(char c){
    while(UART0_FR_R & (1<<5));
    UART0_DR_R = c;
}
void UART_SendString(const char *s){
    while(*s) UART_SendChar(*s++);
}
void UART_SendInt(int32_t v){
    char b[16];
    int i=0;
    if(v==0){ UART_SendChar('0'); return; }
    if(v<0){ UART_SendChar('-'); v=-v; }
    while(v){ b[i++] = (v%10)+'0'; v/=10; }
    while(i--) UART_SendChar(b[i]);
}
void UART_SendFloat(float v){
    if(v < 0){ UART_SendChar('-'); v = -v; }
    int32_t i_part = (int32_t)v;
    int32_t f_part = (int32_t)((v - (float)i_part) * 100);
    UART_SendInt(i_part);
    UART_SendChar('.');
    if(f_part < 10 && f_part >= 0) UART_SendChar('0');
    UART_SendInt(f_part);
}
void UART_Init(){
    SYSCTL_RCGCUART_R |= 1;
    SYSCTL_RCGCGPIO_R |= 1;

    GPIO_PORTA_AFSEL_R |= 0x03;
    GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & ~0xFF) | 0x11;
    GPIO_PORTA_DEN_R |= 0x03;

    UART0_CTL_R &= ~1;
    UART0_IBRD_R = 8;
    UART0_FBRD_R = 44;
    UART0_LCRH_R = 0x60;
    UART0_CTL_R = 0x301;
}

// ------------------- LED -------------------
void LED_Init(){
    SYSCTL_RCGC2_R |= 0x20;
    GPIO_PORTF_LOCK_R = 0x4C4F434B;
    GPIO_PORTF_CR_R = 0x0E;
    GPIO_PORTF_DIR_R |= 0x0E;
    GPIO_PORTF_DEN_R |= 0x0E;
    GPIO_PORTF_DATA_R = 0x08;   // Start green
}

// *** CHANGED: Yellow LED for supply disconnect
void LED_SetStatus(float freq, int supply_present){
    float low = NOMINAL_FREQ * (1.0f - FREQ_TOLERANCE);
    float high = NOMINAL_FREQ * (1.0f + FREQ_TOLERANCE);

    if(!supply_present){
        GPIO_PORTF_DATA_R = 0x0A;   // *** YELLOW (RED + GREEN)
        return;
    }

    if(freq < low || freq > high){
        GPIO_PORTF_DATA_R = 0x02;   // RED
    } else {
        GPIO_PORTF_DATA_R = 0x08;   // GREEN
    }
}

// ------------------- ADC -------------------
void ADC_Init(){
    SYSCTL_RCGCGPIO_R |= (1<<4);
    SYSCTL_RCGCADC_R |= 1;

    GPIO_PORTE_AFSEL_R |= (1<<3);
    GPIO_PORTE_DEN_R &= ~(1<<3);
    GPIO_PORTE_AMSEL_R |= (1<<3);

    ADC0_ACTSS_R &= ~0x08;
    ADC0_EMUX_R &= ~0xF000;
    ADC0_SSMUX3_R = 0;
    ADC0_SSCTL3_R = 0x06;
    ADC0_ACTSS_R |= 0x08;
}
uint16_t ADC_Read(){
    ADC0_PSSI_R = 0x08;
    while(!(ADC0_RIS_R & 0x08));
    uint16_t r = ADC0_SSFIFO3_R & 0xFFF;
    ADC0_ISC_R = 0x08;
    return r;
}

// ------------------- TIMER -------------------
void TIMER0_Init(){
    SYSCTL_RCGCTIMER_R |= 1;
    TIMER0_CTL_R &= ~1;
    TIMER0_CFG_R = 0;
    TIMER0_TAMR_R = 0x2;
    TIMER0_TAILR_R = 0xFFFFFFFF;
    TIMER0_TAPR_R = 0;
    TIMER0_CTL_R |= 1;
}

// ------------------- MAIN -------------------
int main(void){
    UART_Init();
    ADC_Init();
    TIMER0_Init();
    LED_Init();

    UART_SendString("\r\nFrequency Monitor Running...\r\n");

    uint32_t prev=0;
    uint8_t have_prev=0;
    float avg_f=0.0f;
    uint32_t avg_n=0;

    int lastState=0;
    float freq_buffer[FREQ_FILTER_SIZE]={50,50,50,50,50};
    float freq_sum=50.0f * FREQ_FILTER_SIZE;
    int freq_idx=0;

    uint32_t sample_count=0;
    uint32_t meas_count=0;

    uint16_t win_max=0, win_min=0xFFF;

    while(1){
        uint16_t v = ADC_Read();
        if(v > win_max) win_max = v;
        if(v < win_min) win_min = v;

        int state = (v > MID + HYS)?1:(v < MID - HYS)?0:lastState;

        if(lastState==0 && state==1){
            uint32_t t = TIMER0_TAR_R;
            if(have_prev){
                uint32_t dt = (prev>=t)?(prev-t):(prev + (0xFFFFFFFF - t));
                if(dt > 500 && dt < 5000000){
                    avg_f += (float)SYSCLK / (float)dt;
                    avg_n++;
                }
            } else have_prev = 1;
            prev = t;
        }
        lastState = state;

        delay_cycles(300);
        sample_count++;

        if(sample_count >= 5000){
            sample_count = 0;
            meas_count++;

            uint16_t p2p = win_max - win_min;
            int supply_ok = (avg_n > 0 && p2p >= P2P_THRESHOLD);

            if(!supply_ok){
                LED_SetStatus(0,0); // yellow
                UART_SendString("Measurement #");
                UART_SendInt(meas_count);
                UART_SendString(" | WARNING: Supply Disconnected\r\n");

                avg_f=0; avg_n=0;
                win_max=0; win_min=0xFFF;
                continue;
            }

            float F_raw = avg_f / (float)avg_n;
            freq_sum -= freq_buffer[freq_idx];
            freq_buffer[freq_idx] = F_raw;
            freq_sum += F_raw;
            freq_idx = (freq_idx+1) % FREQ_FILTER_SIZE;

            float F = freq_sum / (float)FREQ_FILTER_SIZE;

            LED_SetStatus(F,1);

            float low = NOMINAL_FREQ*(1-FREQ_TOLERANCE);
            float high = NOMINAL_FREQ*(1+FREQ_TOLERANCE);

            UART_SendString("Measurement #");
            UART_SendInt(meas_count);
            UART_SendString(" | Freq: ");
            UART_SendFloat(F);
            UART_SendString(" Hz");

            if(F < low || F > high)
                UART_SendString(" | ERROR: Out of Range\r\n");
            else
                UART_SendString(" | Frequency is in range \r\n");

            avg_f=0; avg_n=0;
            win_max=0; win_min=0xFFF;
        }
    }
}
