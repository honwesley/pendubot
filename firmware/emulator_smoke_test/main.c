#include "stm32f407.h"
#include "pendubot_control.h"
void motor_off(void){}
volatile uint32_t out[16];
static void emit(uint32_t v){ for(int i=28;i>=0;i-=4) USART2->DR="0123456789abcdef"[(v>>i)&15]; USART2->DR='\n'; }
int main(void){
 USART2->CR1=BIT(13)|BIT(3);
 DEMCR|=BIT(24); DWT_CTRL|=1;
 static const float xs[3][4]={{0.1f,-0.1f,0.2f,0.1f},{3.1f,0.1f,0.2f,0.1f},{0.1f,-0.1f,0.2f,0.1f}};
 for(int k=0;k<4;k++) for(int i=0;i<3;i++){ pendubot_state s; pendubot_init(&s,(pendubot_kind)k); s.mode=(i==2);
  uint32_t t=DWT_CYCCNT; float u=pendubot_step(xs[i],&s); t=DWT_CYCCNT-t; emit(t); union{float f;uint32_t u;}c={u}; emit(c.u);} 
 USART2->DR='E'; for(;;){}
}
