/*********************************************************************
*
*      modbus_slave.c
*      main file modbus processing
*      writen by Dang Hieu Nhon
*
*
**********************************************************************/
#include <30F4013.h>

#FUSES NOWDT                    //No Watch Dog Timer
#FUSES CKSFSM                   //Clock Switching is enabled, fail Safe clock monitor is enabled
#FUSES NOBROWNOUT               //No brownout reset

#device ICSP=1
#use delay(crystal=7372800)


#define MODBUS_TYPE MODBUS_TYPE_SLAVE
#define MODBUS_SERIAL_RX_BUFFER_SIZE 32
#define MODBUS_SERIAL_BAUD 9600

#define MODBUS_SERIAL_TIMEOUT      10000 

#define USE_WITH_PC 1

#ifndef USE_WITH_PC
#define MODBUS_SERIAL_INT_SOURCE MODBUS_INT_EXT
#define MODBUS_SERIAL_TX_PIN PIN_F5   // Data transmit pin
#define MODBUS_SERIAL_RX_PIN PIN_F4   // Data receive pin

//The following should be defined for RS485 communication
#define MODBUS_SERIAL_ENABLE_PIN   0   // Controls DE pin for RS485
#define MODBUS_SERIAL_RX_ENABLE    0   // Controls RE pin for RS485
#else
#define MODBUS_SERIAL_INT_SOURCE MODBUS_INT_RDA2
#define MODBUS_SERIAL_ENABLE_PIN (PIN_F2)
#define MODBUS_SERIAL_RX_ENABLE (PIN_F2)
#endif

#define MODBUS_ADDRESS 0x11

#include "modbus.c"

#define INPUT0 (pin_D2)
#define INPUT1 (pin_D8)
#define INPUT2 (pin_F6)
#define INPUT3 (pin_F3)

//digital output
#define OUTPUT0 (pin_B9)
#define OUTPUT1 (pin_B10)
#define OUTPUT2 (pin_B11)
#define OUTPUT3 (pin_B12)
#define OUTPUT4 (pin_D0)
#define OUTPUT5 (pin_D1)
#define OUTPUT6 (pin_F0)
#define OUTPUT7 (pin_F1) 
/*
//dac pins
#define DAC_SELECT PIN_B2
#define DAC_DI     PIN_F2
#define DAC_DO     PIN_F3
#define DAC_CLK    PIN_F6
*/
//Segment Led Driver
#define STB     pin_C13
#define CLK     pin_C14
#define OE      pin_D9
#define DAT     pin_A11

#define TIMER1_VALUE (65536-359)

int16 analog1;
int16 analog_out,data_out_old;
int8 digi_out;
unsigned int8 modbus_addr;
int1 t_bit=0;

unsigned char convert(unsigned char val)
{
   unsigned char buffer;
   switch(val)
   {      
      case 0: buffer = 0b01001000; break;
      case 1: buffer = 0b11101101; break;
      case 2: buffer = 0b10011000; break;
      case 3: buffer = 0b10001001; break;
      case 4: buffer = 0b00101101; break;
      case 5: buffer = 0b00001011; break;
      case 6: buffer = 0b00001010; break;
      case 7: buffer = 0b11101001; break;
      case 8: buffer = 0b00001000; break;
      case 9: buffer = 0b00001001; break;
      default: buffer = 0b10111111;
   }
   return buffer;
}

void ledWrNum(unsigned int val)
{
   unsigned char i, j, buffer, st[3],t[3];

   if(val>999)
   {
      for(i = 0; i < 3; i++)
         st[i] = 0b11111101;
   }
   else
   {
      if(val == 0)
      {
         st[0] = convert(0);
         for(i = 1; i < 3; i++)
            st[i] = 0xFF;
      }
      else
      {
         i = 0;
         while(val != 0)
         {
            st[i] = val%10;
            st[i] = convert(st[i]);
            val = val/10;
            i++;
         }         
         for(j = i; j < 3; j++)
            st[j] = 0xBF;               
      }
   }

   for(i=0;i<3;i++) t[i] = st[2-i];
  // for(i=0;i<3;i++) {st[i] = t[i];t[i] = 0;}
   output_low(STB);      
   for(i = 0; i < 3; i++)
   {
      buffer = 0x01;
      for(j = 0; j < 8; j++)
      {
         output_low(CLK);
         if(st[i] & buffer)   output_high(DAT);
         else         output_low(DAT);
         output_high(CLK);
         buffer <<= 1;
      }
   }
   output_high(STB);
}                           

            

/********************************************************
* Purpose:       Initializes dac device
*                
********************************************************/
/*
void write_dac(int16 value)
{
   int8 low,high;
   high=(value>>8)&0xff;
   low=value&0xff;

   //output_low(DAC_DI);
   //output_high(DAC_SELECT);
   //delay_us(100);
   output_low(DAC_SELECT);
   spi_write(low);
   spi_write(high);
   output_high(DAC_SELECT);
   delay_ms(10);
   //output_low(DAC_SELECT);
}
*/
int16 adc_read(int1 port)
{
   int16 value;
   if(port==0)
   {
      set_adc_channel(0);
      delay_us(10);
      value = read_adc();
   }
   else
   {
      set_adc_channel(1);
      delay_us(10);
      value = read_adc();
   }
   return value;
}

/*This function may come in handy for you since MODBUS uses MSB first.*/
int8 swap_bits(int8 c)
{
   return ((c&1)?128:0)|((c&2)?64:0)|((c&4)?32:0)|((c&8)?16:0)|((c&16)?8:0)
          |((c&32)?4:0)|((c&64)?2:0)|((c&128)?1:0);
}

//CLK and STB
void set_output(int8 port,int1 b)
{
      switch(port)
      {
         case 0:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT0,b);
             }
         break;
         case 1:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT1,b);
             }
         break;
         case 2:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT2,b);
             }
         break;
         case 3:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT3,b);
             }
         break;
         case 4:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT4,b);
             }
         break;
         case 5:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT5,b);
             }
         break;
         case 6:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT6,b);
             }
         break;
         case 7:
            {
               output_bit(CLK, 0);
               delay_us(5);
               output_bit(CLK, 1);
               output_bit(OUTPUT7,b);
             }
        // output_bit(CLK, 0);
      }
}

/*****************************************************
* 0.139ms cycle
* 50ms pulse
******************************************************/
/*
#INT_TIMER1 
void isr_timer1()
{
   set_timer1(TIMER1_VALUE);
  // output_bit(OE,t_bit);
   t_bit=~t_bit;   
}
*/

void main()
{
   int16 i = 0;
   int8 coils = 0;   
   int1 b0,b1,b2,b3,b4,b5,b6,b7;
   int16 event_count = 0;
   int16 reg_addr;   
   output_bit(OE,0);
   setup_oscillator(False);
   
   setup_adc_ports(sAN0|sAN1);
   setup_adc(ADC_CLOCK_INTERNAL);
//setup spi
//   setup_spi(SPI_MASTER | SPI_L_TO_H | SPI_CLK_DIV_16);
   setup_timer1(TMR_INTERNAL|TMR_DIV_BY_256);
   set_timer1(TIMER1_VALUE);
   t_bit=0;

//set up input pins

   modbus_init();
//read modbus address from eeprom

modbus_addr=read_eeprom(0x10);
if(modbus_addr==0xff)
{
   modbus_addr=0x11;
   write_eeprom(0x10,0x11);
}  
   set_output(0,0);
   set_output(1,0);
   set_output(2,0);
   set_output(3,0);
   set_output(4,0);
   set_output(5,0);
   set_output(6,0);
   set_output(7,0);
   
   analog_out=0;
 //  write_dac(0);
   digi_out=0;   
   ledWrNum(modbus_addr);
   i = 0;
while(TRUE)
   {
      ledWrNum(modbus_addr);
      while(!modbus_kbhit());
     
      //check address against our address, 0 is broadcast
      if((modbus_rx.address == modbus_addr) || modbus_rx.address == 0)
      {
         switch(modbus_rx.func)
         {
            case FUNC_READ_COILS:    //read coils
               if(modbus_rx.data[0] || modbus_rx.data[2] ||
                  modbus_rx.data[1] > 16 || modbus_rx.data[3]+modbus_rx.data[1] > 16)
                  modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
               else
               {
                  int8 data;
                
                  data= swap_bits(digi_out);
                  data = data>>(modbus_rx.data[1]);      //move to the starting coil
                  data = data & (0xFF>>(8-modbus_rx.data[3]));  //0 out values after quantity
                  modbus_read_coils_rsp(modbus_addr, 0x01, &data);                     
                  event_count++;
               }
               break;
            //Doc cac dau vao
            case FUNC_READ_DISCRETE_INPUT:    //read inputs
               if(modbus_rx.data[0] || modbus_rx.data[2] ||
                  modbus_rx.data[1] > 16 || modbus_rx.data[3]+modbus_rx.data[1] > 16)
                  modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
               else
               {
                  int8 data;
                //output_low(OUTPUT7);
                  b0=input(INPUT0);
                  if (b0)
                  bit_set(coils,0);
                  else
                  bit_clear(coils,0);
                  b1=input(INPUT1);
                  if (b1)
                  bit_set(coils,1);
                  else
                  bit_clear(coils,1);
                  b2=input(INPUT2);
                  if (b2)
                  bit_set(coils,2);
                  else
                  bit_clear(coils,2);
                  b3=input(INPUT3);
                  if (b3)
                  bit_set(coils,3);
                  else
                  bit_clear(coils,3);
                  /*b4=input(INPUT4);
                  if (b4)
                  bit_set(coils,4);
                  else
                  bit_clear(coils,4);
                  b5=input(INPUT5);
                  if (b5)
                  bit_set(coils,5);
                  else
                  bit_clear(coils,5);
                  b6=input(INPUT6);
                  if (b6)
                  bit_set(coils,6);
                  else
                  bit_clear(coils,6);
                  b7=input(INPUT7);
                  if (b7)
                  bit_set(coils,7);
                  else
                  bit_clear(coils,7);*/
              
                  data = coils>>(modbus_rx.data[1]);      //move to the starting coil
                  data = data & (0xFF>>(8-modbus_rx.data[3]));  //0 out values after quantity

                  modbus_read_discrete_input_rsp(modbus_addr, 0x01, &data);
                     
                  event_count++;
               }
               break;
            //Doc cac thanh ghi luu
            case FUNC_READ_HOLDING_REGISTERS:

            reg_addr=make16(modbus_rx.data[0],modbus_rx.data[1]);

            if(reg_addr > 9990)
               modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
               else
               {
                  if(reg_addr==0)
                  {
                     modbus_read_holding_registers_rsp(modbus_addr,2,&analog_out);
                  }
                  else if(reg_addr==9989)
                  {
                     int8 data;
                     data=read_eeprom(0x10);
                     modbus_read_holding_registers_rsp(modbus_addr,1,&data);
                  }                                  
                  event_count++;
               }
               break;
            //Doc thanh ghi
           case FUNC_READ_INPUT_REGISTERS:
            reg_addr=make16(modbus_rx.data[0],modbus_rx.data[1]);
                 if(reg_addr > 2)
                  modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
                  if(reg_addr==0)
                  {
                     //read analog input 0
                     analog1=adc_read(0);
                     modbus_read_input_registers_rsp(modbus_addr,2,&analog1);
                  }
                  else if(reg_addr==1)
                  {
                     analog1=adc_read(1);
                     modbus_read_input_registers_rsp(modbus_addr,2,&analog1);
                  }
            event_count++;
          break;
          //Ghi ra cac dau ra so + ghi dia chi vao day
            case FUNC_WRITE_SINGLE_COIL:      //write coil
 
               break;
          //Ghi thanh ghi dia chi + thanh ghi gia tri DAC
            case FUNC_WRITE_SINGLE_REGISTER:
            reg_addr=make16(modbus_rx.data[0],modbus_rx.data[1]);
               if(reg_addr>9990)
                  modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
               else
               {
               if(reg_addr==0)
               {
                  //output_low(OUTPUT4);
                  //the registers are stored in little endian format
                  analog_out = make16(modbus_rx.data[3],modbus_rx.data[2]);
                     //write to dac
              //    write_dac(analog_out);
                  modbus_write_single_register_rsp(modbus_addr,
                               make16(modbus_rx.data[0],modbus_rx.data[1]),
                               make16(modbus_rx.data[2],modbus_rx.data[3]));
                //  write_dac(analog_out);
               }
               else if(reg_addr==9989)
               {
                     modbus_addr=modbus_rx.data[3];
                     write_eeprom(0x10,modbus_addr);
                     modbus_write_single_register_rsp(modbus_addr,
                     make16(modbus_rx.data[0],modbus_rx.data[1]),
                     make16(modbus_rx.data[2],modbus_rx.data[3]));
               //modbus_addr=read_eeprom(0x10);
                     ledWrNum(modbus_addr);
               }
               event_count++;
               }               
               break;
            //Ghi du lieu ra cac dau ra so
            case FUNC_WRITE_MULTIPLE_COILS: 
               if(modbus_rx.data[0] || modbus_rx.data[2] ||
                  modbus_rx.data[1] >= 8 || modbus_rx.data[3]+modbus_rx.data[1] > 8)
                  modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_DATA_ADDRESS);
                  
               else
               {     
                  if((modbus_rx.data[5]== 0x01)||(modbus_rx.data[5] == 0)) // neu nhan tin hieu binh thuong khi trang thai la bt hoac khong con loi gi 
                  {
                     data_out_old = 0x01;                   
                     set_output(0,0);
                     ledWrNum(modbus_addr);
                  }
                  else
                  {
                     if(((modbus_rx.data[5]&0x01) == 0x01) && (data_out_old !=0x01))// nhan duoc tin hieu chuyen ve trang thai binh thuong khi trang thai truoc bi co loi
                     {
                        data_out_old = 0x01;
                        set_output(0,0);
                        ledWrNum(modbus_addr);
                     }      
                     else
                     {
                        if((modbus_rx.data[5] != 0x01) && (data_out_old == 0x01))// nhan duoc tin hieu chuyen ve trang thai loi khi trang thai truoc la binh thuong
                        {
                           modbus_rx.data[5] = modbus_rx.data[5]&0xFE;  
                        }
                        
                        data_out_old = modbus_rx.data[5];
                        
                        if((data_out_old&0x02)==0x02)  set_output(0,1); // Loi thap ap                      
                        else  set_output(0,0);                      
                     }                    
                  }
                  ledWrNum(modbus_addr);                
                  modbus_write_multiple_coils_rsp(modbus_addr,
                  make16(modbus_rx.data[0],modbus_rx.data[1]),
                  make16(modbus_rx.data[2],modbus_rx.data[3]));
                  event_count++;  
               } 
               digi_out = swap_bits(data_out_old);
               break;

               default:    //We don't support the function, so return exception
               modbus_exception_rsp(modbus_addr,modbus_rx.func,ILLEGAL_FUNCTION);
         }
      }
  }
}
