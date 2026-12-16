#if defined(GAR_REMOTE)
#include "../remote_esp8266/remote_esp8266.ino"
#elif defined(GAR_CAR)
#include "../car_esp32/car_esp32.ino"
#else
#error "Select the remote or car PlatformIO environment"
#endif
