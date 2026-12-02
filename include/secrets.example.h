#ifndef SECRETS_H
#define SECRETS_H

// Copy this file to include/secrets.h (gitignored, never committed) and fill it
// in. Everything here is optional and only a starting value: once WiFi or the
// Factree settings are saved on the drill's own web page (WiFi and Factree
// settings), the saved values are used instead.
//
// With no WiFi saved and none here, the drill starts its own open setup
// network "98CellDrill": join it, open http://192.168.4.1/ and enter the WiFi
// and the Factree device id and machine key there.

#define WIFI_SSID "your-wifi-network"
#define WIFI_PASSWORD "your-wifi-password"

// From the Factree app, when the machine is registered (both or neither).
// #define FACTREE_DEVICE_ID "your-device-id"
// #define FACTREE_MACHINE_KEY "your-machine-key"

// Server, if not production.
// #define FACTREE_DEFAULT_BASE_URL "https://api.factree.com.au"

#endif // SECRETS_H
