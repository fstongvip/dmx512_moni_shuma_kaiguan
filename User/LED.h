/*
 * LED.h
 *
 *  Created on: 2023Äê12ÔÂ23ÈÕ
 *      Author: 75219
 */

#ifndef USER_LED_H_
#define USER_LED_H_

#ifdef __cplusplus
 extern "C" {
#endif

#include "ch32v30x.h"

void LED_init(void);
void LED_run_set(u8 liang);
void LED_alm_set(u8 liang);
void LED_alm_shan(void);
void LED_run_shan(void);
void LED_loop(void);


#ifdef __cplusplus
}
#endif


#endif /* USER_LED_H_ */
