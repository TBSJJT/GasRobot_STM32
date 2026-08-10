#ifndef MOTO_H
#define MOTO_H
#include "sys.h"

/**********************位带操作**************************/

#define d1   PCout(6)
#define s1   PDout(11)
void Moto_Init(void);
#endif

/**********************全局变量**************************
extern int Speed1,set_Speed1;
extern int Speed2,set_Speed2;
extern int moto_left;
extern int moto_right;


void Moto_Init(void);
void Moto_dir(double x,double y);
int  My_Abs(int x);
int16_t Dead_zone(int16_t Moto_pwm , int16_t zone);
*******************************************************/



