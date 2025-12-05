#include <stdio.h>
#include <stdlib.h>
#include <rc/servo.h>
#include <rc/pthread.h>
#include <rc/time.h>


static int ch;
static int num_channels = RC_SERVO_CH_MAX; // Number of channels available
static int running; 
static int width_us; // global variable for pulse width to send to escs


// background thread to send pulses at
static void* __send_pulse(__attribute__ ((unused)) void *params) {
   while (running) {
       rc_servo_send_pulse_us(ch, width_us);
       rc_usleep(20000);
   }
}


int main() {


   // Initialize the servo controller
   if (rc_servo_init() == -1) {
       fprintf(stderr, "ERROR: failed to initialize servo controller\n");
       return -1;
   }


   // Select channel
   printf("Available Servo Channels: 1 to %d\n", num_channels);
   printf("Enter the Servo Channel to calibrate: ");
   if (scanf("%d", &ch) != 1) {
       fprintf(stderr, "ERROR: Invalid input\n");
       rc_servo_cleanup();
       return -1;
   }


   // Validate the channel number
   if (ch < 1 || ch > num_channels) {
       fprintf(stderr, "ERROR: Channel number must be between 1 and %d\n", num_channels);
       rc_servo_cleanup();
       return -1;
   }


   // Start calibration
   printf("Starting calibration on Servo channel %d...\n", ch);
   width_us = 2000;
   running = 1;
  
   // Create thread to send servo command (non-blocking)
   pthread_t send_pulse_thread;
   if (rc_pthread_create(&send_pulse_thread, __send_pulse, (void*) NULL, SCHED_OTHER, 0) == -1) {
       fprintf(stderr, "ERROR: failed to create thread.\n");
       rc_servo_cleanup();
       return -1;
   }


   printf("\n");
   printf("Now apply power to the ESC. (Plug in the battery)\n");
   printf("Press enter again after the ESC finishes chirping\n");
   getchar();
   getchar();


   // now send lower bound
   printf("\n");
   printf("Sending minimum pulse width\n");
   printf("Press enter again after the ESC chirp to finish calibration\n");
   width_us = 1000;
   getchar();


   // Cleanup and close
   printf("\nCalibration complete, check with rc_test_escs\n");


   running = 0;
   rc_pthread_timed_join(send_pulse_thread, NULL, 1.0);
   rc_servo_cleanup();


   return 0; 
}
