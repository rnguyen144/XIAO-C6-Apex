#pragma once
#define APEX_FW       "apex-1.5.0"
#define APEX_SSID     "Apex"
#define APEX_PASS     "apextimer1"   // at least 8 characters; also protects firmware updates
#define APEX_CHANNEL  11             // away from Mapache (channel 6) and home routers crowding channel 1
#define APEX_IP       192, 168, 77, 1 // not 192.168.4.1: some home routers (eero) use that
#define APEX_WS_PORT  81
#define APEX_CAR_PORT 4210          // UDP: the OBD board (XIAO-C6-Apex-OBD)
#define APEX_CAM_PORT 4211          // UDP: the camera board (XIAO-C6-Apex-CAM)
#define APEX_CAM_IP   192, 168, 77, 2 // its address, also when it hosts the network
