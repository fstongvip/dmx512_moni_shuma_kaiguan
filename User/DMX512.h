#ifndef __DMX512_H
#define __DMX512_H

#ifdef __cplusplus
 extern "C" {
#endif

#define  DMX_RX     0
#define  DMX_TX     1

#define  DMX_TX_SEND_BREAK     0
#define  DMX_TX_SEND_MAB       1
#define  DMX_TX_SEND_DATA      2
typedef struct DMX_RX_DATA {
    unsigned char HEAD[2];
    unsigned char DMX[512];
}dmx_rx_data,*pdmx_rx_data;
typedef struct DMX_TX_DATA {
    unsigned char HEAD;
    unsigned char DMX[512];
}dmx_tx_data,*pdmx_tx_data;
void DMX_Init(void);
void DMX_Timer_TX_Init(void);
void DMX_Poll(void);


#ifdef __cplusplus
}
#endif

#endif 
