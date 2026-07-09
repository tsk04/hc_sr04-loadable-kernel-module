/**
 * @file pru.c
 * PRU program to handle sensor management, and send TOF measurements to the kernel module through shared memory with an interrupt
 */

#include <stdint.h>

volatile register uint32_t __R30; // for OUT: pr1_pru0_pru_r31_3 / PIN28 / TRIG
volatile register uint32_t __R31; // for IN: pr1_pru0_pru_r30_5 / PIN27 / ECHO

#define TRIG (1 << 5) // r30_5, mask 5
#define ECHO (1 << 3) // r31_3, mask 3
#define ECHO_1 (1 << 5) // r31_5
#define ECHO_2 (1 << 16) // r31_16

#define SENSOR_COUNT 1 // max 3 hardcoded
#define SHARED_MEMORY 0x00010000
#define MAX_SIZE 16
#define MAX_WAIT 7600000

#define DELAY 183

typedef struct {
    uint32_t sensor_count;
    uint32_t latest[SENSOR_COUNT];
    uint32_t history[SENSOR_COUNT][MAX_SIZE];
    uint32_t index[SENSOR_COUNT];
    uint32_t sequence;
} data_t;

volatile data_t *data = (volatile data_t *) SHARED_MEMORY;
static uint32_t echo_mask[SENSOR_COUNT];

// initialize the echo mask based on number of sensors specified
void init_echo_mask(void){ 
    if (SENSOR_COUNT >= 1){ echo_mask[0] = ECHO; }
    if (SENSOR_COUNT >= 2){ echo_mask[1] = ECHO_1; }
    if (SENSOR_COUNT >= 3){ echo_mask[2] = ECHO_2; }
}
 
// circular buffer to store data
static void store_data(uint32_t sensor, uint32_t x){
    data->history[sensor][data->index[sensor]] = x;
    if (++data->index[sensor] >= MAX_SIZE) { data->index[sensor] = 0; }
}

static void measure(uint32_t tof[]){
    uint32_t i, r31;
    uint32_t wait_mask = 0;
    uint32_t active_mask = 0;
    uint32_t done_mask = 0;
    uint32_t completion;
    uint32_t tick = 0;
    uint32_t current_mask;

    // set each sensor as waiting
    for (i = 0; i < SENSOR_COUNT; i++){
        tof[i] = 0;
        wait_mask |= echo_mask[i];
    }
    completion = wait_mask;

    while (done_mask != completion && tick < MAX_WAIT){
        r31 = __R31;
        for (i = 0; i < SENSOR_COUNT; i++){
            current_mask = echo_mask[i]; // get current sensor mask
            if (current_mask & done_mask) { continue; } // skip if done already
            
            // if waiting, convert to active
            else if (current_mask & wait_mask){
                if (r31 & current_mask){
                    wait_mask &= ~current_mask; // bitwise AND to set to 0
                    active_mask |= current_mask; // set to active
                }
            } 

            else if (current_mask & active_mask){
                if (r31 & current_mask){ tof[i] += 1; } // count tick if still active
                else { // falling edge
                    active_mask &= ~current_mask;
                    done_mask |= current_mask;
                }
            }
        }
        __delay_cycles(DELAY);
        tick++;
    }

    // clear data if sensor doesn't go off in the first place
    for (i = 0; i < SENSOR_COUNT; i++){ if (wait_mask & echo_mask[i]) { tof[i] = 0; } } 
}


void main(){
    uint32_t i, j;
    uint32_t tof[SENSOR_COUNT];

    init_echo_mask();

    // reset everything to 0
    data->sensor_count = SENSOR_COUNT;
    data->sequence = 0;
    for (i = 0; i < SENSOR_COUNT; i++) {
        data->latest[i] = 0;
        data->index[i] = 0;
        tof[i] = 0;
        for (j = 0; j < MAX_SIZE; j++)
            data->history[i][j] = 0;
    }

    while(1){
        __R30 |= TRIG; // set TRIG to HI
        __delay_cycles(2000); // 10 us at 200MHz = 2000 clock cycles
        __R30 &= ~TRIG; // set TRIG to LO

        measure(tof);
        for (i = 0; i < SENSOR_COUNT; i++){
            data->latest[i] = tof[i];
            store_data(i, tof[i]);
        }

        data->sequence++; // increment sequence number
        __R31 = (1u << 5) | 19; // fire interrupt to processor
        __delay_cycles(20000000); // wait 100ms
    }

}

 