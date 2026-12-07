// l = lift on/off   z = thrust (hold key)   u = faster   i = slower   x = stop all
// a = servo 45° left   d = servo 45° right   s = servo center
#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>

#define MAX_DUTY 182 //182: 12 V ÷ 16.8 V × 255 means the fans get about 12 V average with full packs.
#define T_MIN    60    // lowest thrust duty that still spins the fan (tune by testing)
#define T_STEP   10    // speed change per u / i press
#define HOLD_MS  8000  // thrust stays on this long after the last 'z' received
#define SERVO_CENTER 1500
#define SERVO_45     100

// functions that controls the speed of the fans (thrust and lift) by changing the PWM duty cycle
void set_thrust_duty(uint8_t duty){
    if (duty >MAX_DUTY){duty = MAX_DUTY;}
    OCR0A=duty;
}
void set_lift_duty(uint8_t duty){
    if (duty >MAX_DUTY){duty = MAX_DUTY;}
    OCR0B=duty;
}
void set_servo_us(uint16_t us){
    
    OCR1A = us * 2;             // 1 timer tick = 0.5 us
}

int main(){
    set_lift_duty(0);
    set_thrust_duty(0);
    TCCR0A = (1<<COM0A1)|(1<<COM0B1)|(1<<WGM00);
    TCCR0B = (1<<CS01)|(1<<CS00);
    DDRD  |= (1<<PD5)|(1<<PD6);

    UBRR0  = 103;
    UCSR0B = (1<<RXEN0)|(1<<TXEN0);
    UCSR0C = (1<<UCSZ01)|(1<<UCSZ00);

    // servo setup bullshit
    TCCR1A = (1<<COM1A1)|(1<<WGM11);
    TCCR1B = (1<<WGM13)|(1<<WGM12)|(1<<CS11);
    ICR1   = 39999;
    set_servo_us(SERVO_CENTER);
    DDRB  |= (1<<PB1);

    int16_t  speed = 182;   // thrust duty used while z is held
    uint16_t hold  = 0;     // ms of thrust left
    uint8_t  lift  = 0;     // 0 = off, 1 = on

    for(;;){
        if (UCSR0A & (1<<RXC0)){        // a key arrived
            char c = UDR0;

            if (c == 'z') hold = HOLD_MS;
            else if (c == 'u') speed += T_STEP;
            else if (c == 'i') speed -= T_STEP;
            else if (c == 'l'){
                lift = !lift;                        // flip on/off
                set_lift_duty(lift ? MAX_DUTY : 0);
            }
            else if (c == 'x'){                      // stop all
                hold = 0;
                lift = 0;
                set_lift_duty(0);
            }
            else if (c == 'a') set_servo_us(SERVO_CENTER - SERVO_45);  // left
            else if (c == 'd') set_servo_us(SERVO_CENTER + SERVO_45);  // right
            else if (c == 's') set_servo_us(SERVO_CENTER);             // center

            if (speed > MAX_DUTY) speed = MAX_DUTY;
            if (speed < T_MIN)    speed = T_MIN;
        }

        if (hold > 0){set_thrust_duty(speed);}
        else{
            set_thrust_duty(0);}
        if (hold > 0) hold--;
        _delay_ms(1);
    }

}