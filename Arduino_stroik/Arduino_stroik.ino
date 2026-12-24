#include <SPI.h>
#include <Wire.h>
#include <CST816S.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Arduino_Portenta_OTA.h>

#include "SDMMCBlockDevice.h"
#include "FATFileSystem.h"

#include "UI.h"
#include "silnik.h"
#include "TunerML.h"

#define TFT_BLK 6
#define TOUCH_INT 13

SDMMCBlockDevice block_device;
mbed::FATFileSystem fs("fs"); 

Adafruit_ST7789 display = Adafruit_ST7789(7, 10, 8, 9, -1);
CST816S touch(11, 12, -1, 13);

// Zmienne aplikacji
bool wifi_enabled = false;
float sensitivity = 0.50; 
float noise_limit = 0.40;

const float T_THRESH = 0.85; 
const int MOTOR_MS = 150;

const char* NOTES[6] = {"E", "A", "D", "G", "B", "e"};
const char* EI_LABELS[6] = {"E_low", "A", "D", "G", "B", "E_high"};

// Zaktualizowane ekrany interfejsu
enum Screen { MENU, TUNER, SETTINGS, WIFI_LIST, KEYBOARD, MONITOR, INFO, UPDATE_SCREEN, PARAM_SCREEN, LEARN, FILE_MANAGER };
Screen current_screen = MENU;
enum TunerState { IDLE, START, ANALYZE, T_SUCCESS };
TunerState tuner_state = IDLE;

int cur_string = 0;

String ssid_sel = "", pass_in = "";
bool show_pass = false; 

int kbd_state = 0; 
bool touch_active = false;
int16_t touch_start_x = 0;
int wifi_idx = 0, wifi_total = 0;

unsigned long last_clock_update = 0;
int fake_h = 12, fake_m = 30;
WiFiUDP ntpUDP;

// === ZAPIS I ODCZYT WIFI Z KARTY SD ===

void save_wifi_to_sd(String ssid, String pass) {
    FILE *f = fopen("/fs/wifi.txt", "w");
    if (f != NULL) {
        fprintf(f, "%s\n%s\n", ssid.c_str(), pass.c_str());
        fclose(f);
        Serial.println("Dane WiFi zapisane w /fs/wifi.txt");
    } else {
        Serial.println("Blad zapisu pliku na karcie SD!");
    }
}

void load_wifi_from_sd() {
    delay(200); 
    FILE *f = fopen("/fs/wifi.txt", "r");
    if (f != NULL) {
        char saved_ssid[64] = {0};
        char saved_pass[64] = {0};
        
        if (fgets(saved_ssid, sizeof(saved_ssid), f) != NULL) {
            saved_ssid[strcspn(saved_ssid, "\r\n")] = 0; 
            
            if (fgets(saved_pass, sizeof(saved_pass), f) != NULL) {
                saved_pass[strcspn(saved_pass, "\r\n")] = 0;
            }
            fclose(f);
            
            if (strlen(saved_ssid) > 0 && saved_ssid[0] != '\0') {
                Serial.print("Karta SD wczytana pomyślnie. Laczenie z: ");
                Serial.println(saved_ssid);
                
                WiFi.begin(saved_ssid, saved_pass);
                wifi_enabled = true;
                return;
            }
        } else {
            fclose(f);
        }
    }
    Serial.println("Karta SD: Brak poprawnej konfiguracji w wifi.txt");
}

void check_and_perform_OTA() {
    show_update_screen("Lacznie z serwerem...");
    if (WiFi.status() != WL_CONNECTED) {
        show_update_screen("Brak polaczenia WiFi!");
        delay(2500); return;
    }

    // Używamy pamięci WEWNĘTRZNEJ QSPI, celując w przygotowaną przez Ciebie Partycję nr 2 (5MB)
    Arduino_Portenta_OTA_QSPI ota(QSPI_FLASH_FATFS_MBR, 2);
    
    if (!ota.isOtaCapable()) {
        show_update_screen("Bootloader nie wspiera OTA!");
        Serial.println("BŁĄD: Zaktualizuj bootloader za pomocą STM32H747_manageBootloader!");
        delay(2500); return;
    }

    Serial.println("Inicjalizacja pamięci QSPI (Partycja 2)...");
    if (ota.begin() != Arduino_Portenta_OTA::Error::None) {
        show_update_screen("Blad pamieci QSPI!");
        Serial.println("BŁĄD: Nie można zainicjować Partycji 2 w wewnętrznej pamięci QSPI.");
        delay(2500); return;
    }

    show_update_screen("Pobieranie. Nie wylaczaj...");
    String ota_url = "https://github.com/ARDUDROID/guitar_tunner/releases/latest/download/firmware.ota";
    
    Serial.println("Rozpoczynam pobieranie z GitHuba...");
    int downloaded = ota.download(ota_url.c_str(), true); // true = obsługa HTTPS
    
    Serial.print("Status pobierania (bajty lub blad): ");
    Serial.println(downloaded);

    if (downloaded > 0) {
        show_update_screen("Rozpakowywanie...");
        Serial.println("Pobrano poprawnie. Rozpoczynam dekompresje LZSS...");
        
        int decomp = ota.decompress();
        Serial.print("Status dekompresji: ");
        Serial.println(decomp);
        
        if (decomp >= 0) {
            show_update_screen("Zapis aktualizacji...");
            Serial.println("Dekompresja udana. Zapisywanie do pamieci Flash...");
            
            Arduino_Portenta_OTA::Error err = ota.update();
            Serial.print("Kod bledu zapisu OTA: ");
            Serial.println((int)err);
            
            if (err == Arduino_Portenta_OTA::Error::None) {
                show_update_screen("Sukces! Restartuje...");
                Serial.println("Zakonczono sukcesem. Restart.");
                delay(1500);
                ota.reset(); 
            }
        } else {
            Serial.println("BŁĄD DEKOMPRESJI: Pobrany plik nie jest w formacie LZSS (.ota) lub jest uszkodzony.");
        }
    } else {
        Serial.println("BŁĄD POBIERANIA: Sprawdź URL, dostepność pliku 'firmware.ota' lub certyfikaty.");
    }

    show_update_screen("Blad aktualizacji!");
    Serial.println("OTA: Proces nieudany.");
    delay(2500);
}

void setup() {
    Serial.begin(115200);
    silnik_init(); Wire.begin(); touch.begin(FALLING);
    pinMode(TFT_BLK, OUTPUT); digitalWrite(TFT_BLK, HIGH);
    display.init(240, 280); display.setRotation(2);
    
    if (fs.mount(&block_device) == 0) {
        Serial.println("Karta SD zamontowana.");
        load_wifi_from_sd(); 
    }

    ml_init(); ui_init(); 
    char ts[6]; sprintf(ts, "%02d:%02d", fake_h, fake_m);
    show_menu(String(ts));
}

void syncTime() {
    if (WiFi.status() == WL_CONNECTED) {
        ntpUDP.begin(2390);
        byte packetBuffer[48]; memset(packetBuffer, 0, 48);
        packetBuffer[0] = 0b11100011; packetBuffer[1] = 0; packetBuffer[2] = 6; packetBuffer[3] = 0xEC;
        ntpUDP.beginPacket("pool.ntp.org", 123); ntpUDP.write(packetBuffer, 48); ntpUDP.endPacket();
        delay(100);
        if (ntpUDP.parsePacket()) {
            ntpUDP.read(packetBuffer, 48);
            unsigned long highWord = word(packetBuffer[40], packetBuffer[41]);
            unsigned long lowWord = word(packetBuffer[42], packetBuffer[43]);
            fake_h = ((highWord << 16 | lowWord) - 2208988800UL + 3600 % 86400L) / 3600;
            fake_m = (((highWord << 16 | lowWord) - 2208988800UL + 3600) % 3600) / 60;
            char ts[6]; sprintf(ts, "%02d:%02d", fake_h, fake_m);
            if(current_screen == MENU) update_menu_time(String(ts));
        }
    }
}

void loop() {
    if (millis() - last_clock_update > 60000) {
        last_clock_update = millis();
        fake_m++; if(fake_m>59){fake_m=0; fake_h++; if(fake_h>23)fake_h=0;}
        if (wifi_enabled) syncTime();
        char ts[6]; sprintf(ts, "%02d:%02d", fake_h, fake_m);
        if(current_screen == MENU) update_menu_time(String(ts));
    }
    switch (current_screen) {
        case TUNER: run_tuner_logic(); break;
        case MONITOR: run_monitor_logic(); break;
        default: handle_touch_main(); break;
    }
    delay(5);
}

void go_back() {
    tuner_state = IDLE;
    if (current_screen == INFO || current_screen == UPDATE_SCREEN || current_screen == PARAM_SCREEN || current_screen == WIFI_LIST) {
        current_screen = SETTINGS; show_settings_list(); // <--- POPRAWKA: Usunięto parametr
    } else {
        current_screen = MENU; 
        char ts[6]; sprintf(ts, "%02d:%02d", fake_h, fake_m);
        show_menu(String(ts));
    }
}

void handle_touch_main() {
    touch.read_touch();
    if (touch.data.points > 0) {
        if (!touch_active) {
            touch_active = true;
            touch_start_x = touch.data.x;
            int16_t x = touch.data.x; int16_t y = touch.data.y;

            if (current_screen == MENU) {
                if (y > 80 && y < 120) {
                    if(x > 20 && x < 100) { current_screen = TUNER; tuner_state = START; cur_string = 0; }
                    if(x > 140 && x < 220) { current_screen = SETTINGS; show_settings_list(); } // <--- POPRAWKA
                }
                else if (y > 150 && y < 190) {
                    if(x > 20 && x < 100) { current_screen = MONITOR; show_monitor(); }
                    if(x > 140 && x < 220) { current_screen = LEARN; show_learn_screen(); } 
                }
                else if (y > 220 && y < 255 && x > 20 && x < 220) {
                    current_screen = FILE_MANAGER; show_file_manager(); 
                }
            } 
            else if (current_screen == SETTINGS) {
                if (y < HEADER_H) { go_back(); }
                else if (y > 60 && y < 95) {
                    if (x > 15 && x < 115) { current_screen = UPDATE_SCREEN; check_and_perform_OTA(); go_back(); }
                    if (x > 125 && x < 225) { current_screen = INFO; show_info_screen(); }
                }
                else if (y > 110 && y < 145) {
                    if (x > 15 && x < 115) { 
                        current_screen = WIFI_LIST; display.fillScreen(C_BG_MAIN);
                        wifi_total = WiFi.scanNetworks(); wifi_list_init(wifi_total);
                    }
                    if (x > 125 && x < 225) { current_screen = PARAM_SCREEN; show_param_screen(sensitivity); } 
                }
                else if (y > 160 && y < 195) {
                    if (x > 15 && x < 115) { current_lang = (current_lang == LANG_PL) ? LANG_EN : LANG_PL; show_settings_list(); } // <--- POPRAWKA
                    if (x > 125 && x < 225) { run_motor_test(); show_settings_list(); } // <--- POPRAWKA
                }
                // <--- POPRAWKA: Usunięto starą logikę suwaka stąd, przeniesiona do PARAM_SCREEN
            }
            else if (current_screen == PARAM_SCREEN) {
                if (y < HEADER_H) { go_back(); }
                // Nowa obsługa suwaka w menu Parametry
                else if (y > 100 && y < 150 && x > 20 && x < 170) {
                    sensitivity = (x - 20) / 150.0;
                    if(sensitivity < 0.05) sensitivity = 0.05;
                    if(sensitivity > 0.95) sensitivity = 0.95;
                    update_param_slider(sensitivity);
                }
            }
            else if (current_screen == INFO || current_screen == UPDATE_SCREEN || current_screen == LEARN || current_screen == FILE_MANAGER) {
                if (y < HEADER_H) { go_back(); }
            }
            else if (current_screen == WIFI_LIST) {
                 if (y < HEADER_H) { go_back(); }
                 else if (x > 190 && y < 150) { if(wifi_idx>0){wifi_idx--; wifi_list_scroll(wifi_idx, wifi_total);} }
                 else if (x > 190 && y >= 150) { if(wifi_idx+4<wifi_total){wifi_idx++; wifi_list_scroll(wifi_idx, wifi_total);} }
                 else {
                    int listY = 50; 
                    for(int i=0; i<4; i++) {
                        int itemY = listY + (i*50);
                        if(y > itemY && y < itemY + 40 && x < 190) {
                             if(wifi_idx+i < wifi_total) {
                                 ssid_sel = WiFi.SSID(wifi_idx+i); pass_in = ""; kbd_state = 0; show_pass = false; 
                                 current_screen = KEYBOARD; show_keyboard(pass_in, kbd_state, show_pass);
                             }
                        }
                    }
                 }
            }
            else if (current_screen == KEYBOARD) {
                if (y < HEADER_H) { go_back(); }
                else if (y >= 50 && y <= 90 && x >= 195 && x <= 235) {
                    show_pass = !show_pass; show_keyboard(pass_in, kbd_state, show_pass);
                }
                else if (y >= 110) {
                    int keyW = 22, keyH = 34, gap = 2;
                    if(y >= 110 && y < 110+keyH) {
                        int c = (x - 2) / (keyW+gap);
                        if(c>=0 && c<10) { pass_in += get_qwerty_char(0, c, kbd_state); update_keyboard_input(pass_in, show_pass); }
                    }
                    else if(y >= 110+keyH+gap && y < 110+2*(keyH+gap)) {
                        int c = (x - 14) / (keyW+gap);
                        if(c>=0 && c<9) { pass_in += get_qwerty_char(1, c, kbd_state); update_keyboard_input(pass_in, show_pass); }
                    }
                    else if(y >= 110+2*(keyH+gap) && y < 110+3*(keyH+gap)) {
                        if(x < 36) { kbd_state = (kbd_state == 0) ? 1 : 0; show_keyboard(pass_in, kbd_state, show_pass); } 
                        else if(x > 240-36) { if(pass_in.length() > 0) { pass_in.remove(pass_in.length()-1); update_keyboard_input(pass_in, show_pass); } } 
                        else {
                            int c = (x - 38) / (keyW+gap);
                            if(c>=0 && c<7) { pass_in += get_qwerty_char(2, c, kbd_state); update_keyboard_input(pass_in, show_pass); }
                        }
                    }
                    else if(y >= 110+3*(keyH+gap)) {
                        if(x < 46) { kbd_state = (kbd_state == 2) ? 0 : 2; show_keyboard(pass_in, kbd_state, show_pass); } 
                        else if(x > 184) { 
                            wifi_connecting(ssid_sel.c_str()); WiFi.begin(ssid_sel.c_str(), pass_in.c_str());
                            int c = 0; while(WiFi.status() != WL_CONNECTED && c < 20) { delay(500); c++; }
                            if (WiFi.status() == WL_CONNECTED) { save_wifi_to_sd(ssid_sel, pass_in); syncTime(); }
                            go_back();
                        } else { pass_in += " "; update_keyboard_input(pass_in, show_pass); }
                    }
                }
            }
        } else {
            if (current_screen != MENU && detect_swipe_back(touch_start_x, touch.data.x)) { go_back(); touch_active=false; }
        }
    } else touch_active = false;
}

void run_tuner_logic() {
    touch.read_touch();
    if (touch.data.points > 0) {
        if (!touch_active) { touch_active = true; touch_start_x = touch.data.x; if (touch.data.y < HEADER_H) { go_back(); return; } }
        else { if (detect_swipe_back(touch_start_x, touch.data.x)) { go_back(); return; } }
    } else touch_active = false;
    
    if (tuner_state == IDLE) return;
    
    if(tuner_state == START) { show_tuner_screen(); tuner_state = ANALYZE; }
    else if(tuner_state == ANALYZE) {
         ei_impulse_result_t result = ml_process();
         float n_val = 0.0, s_val = 0.0;
         for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
             String lbl = String(result.classification[ix].label);
             String lblLow = lbl; lblLow.toLowerCase(); 
             if (lblLow == "noise" || lblLow == "szum") n_val = result.classification[ix].value;
             if (lbl == String(EI_LABELS[cur_string])) s_val = result.classification[ix].value;
         }
         update_tuner_bar(NOTES[cur_string], s_val);
         if (n_val > noise_limit) { tuner_state = START; }
         else if (s_val > T_THRESH) { tuner_state = T_SUCCESS; }
         else if (s_val > sensitivity) { silnik_obroc(cur_string, MOTOR_MS); tuner_state = START; }
         else { tuner_state = START; }
    }
    else if(tuner_state == T_SUCCESS) {
         delay(1000); cur_string++;
         if (cur_string >= 6) { cur_string = 0; go_back(); } 
         else tuner_state = START;
    }
}

void run_monitor_logic() {
    touch.read_touch();
    if (touch.data.points > 0) {
        if (!touch_active) { touch_active = true; touch_start_x = touch.data.x; if (touch.data.y < HEADER_H) { go_back(); return; } }
        else if (detect_swipe_back(touch_start_x, touch.data.x)) { go_back(); return; }
    } else touch_active = false;
    
    ei_impulse_result_t result = ml_process();
    float string_values[6] = {0};
    float noise_val = 0.0;
    
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        String lbl = String(result.classification[ix].label);
        float val = result.classification[ix].value;
        if (lbl == "E_low") string_values[0] = val;
        else if (lbl == "A") string_values[1] = val;
        else if (lbl == "D") string_values[2] = val;
        else if (lbl == "G") string_values[3] = val;
        else if (lbl == "B") string_values[4] = val;
        else if (lbl == "E_high") string_values[5] = val;
        String lblLow = lbl; lblLow.toLowerCase();
        if (lblLow == "noise" || lblLow == "szum") noise_val = val;
    }
    update_monitor_all(NOTES, string_values, noise_val);
}