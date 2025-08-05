#ifndef USER_CONFIG_H
#define USER_CONFIG_H

// Transport configuration
#define TRANSPORT_ARDUINO_SERIAL 
#define ROS_DOMAIN_ID 0

// Communication settings
#define SERIAL_PORT   Serial
#define BAUD_RATE     115200

// Memory configuration  
#define MAX_PUBLISHERS            10
#define MAX_SUBSCRIBERS           10
#define MAX_TOPIC_NAME_SIZE       100
#define MAX_MESSAGE_SIZE          1024

// History configuration
#define HISTORY_SIZE              4

// Enable debug output
#define ENABLE_DEBUG_OUTPUT       1

#endif // USER_CONFIG_H
