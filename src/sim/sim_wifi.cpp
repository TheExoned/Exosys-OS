#ifdef SIMULATOR

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wlanapi.h>
#include <SDL2/SDL.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>
#include <algorithm>

struct SimWifiNet {
    std::string ssid;
    int32_t rssi;
    int auth; // 0=OPEN, 1=WEP, 2=WPA, 3=WPA2
};

static SDL_mutex*              g_wifi_mtx = nullptr;
static std::vector<SimWifiNet> g_wifi_nets;
static volatile int16_t        g_scan_state = -2; // WIFI_SCAN_FAILED
static volatile bool           g_scan_running = false;
static bool                    g_scan_show_hidden = false;

static void ensure_wifi_mtx() {
    if (!g_wifi_mtx) g_wifi_mtx = SDL_CreateMutex();
}

static int map_win_auth(DOT11_AUTH_ALGORITHM algo) {
    switch (algo) {
        case DOT11_AUTH_ALGO_80211_OPEN:       return 0;
        case DOT11_AUTH_ALGO_80211_SHARED_KEY: return 1;
        case DOT11_AUTH_ALGO_WPA:
        case DOT11_AUTH_ALGO_WPA_PSK:          return 2;
        default:                               return 3; // WPA2/RSNA
    }
}

static void run_win_wifi_scan(bool show_hidden) {
    std::vector<SimWifiNet> found;

    DWORD dwCurVer = 0;
    HANDLE hClient = nullptr;
    DWORD rc = WlanOpenHandle(2, nullptr, &dwCurVer, &hClient);
    if (rc != ERROR_SUCCESS) {
        printf("[SIM WIFI] WlanOpenHandle fallo (err=%lu). Servicio WLAN inactivo.\n", (unsigned long)rc);
        fflush(stdout);
    } else {
        PWLAN_INTERFACE_INFO_LIST pIfList = nullptr;
        rc = WlanEnumInterfaces(hClient, nullptr, &pIfList);
        if (rc == ERROR_SUCCESS && pIfList && pIfList->dwNumberOfItems > 0) {
            GUID guid = pIfList->InterfaceInfo[0].InterfaceGuid;
            WlanScan(hClient, &guid, nullptr, nullptr, nullptr);
            SDL_Delay(600);

            PWLAN_AVAILABLE_NETWORK_LIST pNetList = nullptr;
            rc = WlanGetAvailableNetworkList(hClient, &guid, 0, nullptr, &pNetList);
            if (rc == ERROR_ACCESS_DENIED) {
                printf("[SIM WIFI] ERROR_ACCESS_DENIED (5): Activa 'Ubicacion' para apps de escritorio en Windows.\n");
                fflush(stdout);
            } else if (rc == ERROR_SUCCESS && pNetList) {
                for (DWORD i = 0; i < pNetList->dwNumberOfItems; ++i) {
                    const WLAN_AVAILABLE_NETWORK& n = pNetList->Network[i];
                    std::string ssid((const char*)n.dot11Ssid.ucSSID, n.dot11Ssid.uSSIDLength);
                    if (ssid.empty() && !show_hidden) continue;

                    int32_t q = (int32_t)n.wlanSignalQuality;
                    int32_t rssi = (q <= 0) ? -100 : ((q >= 100) ? -50 : (q / 2) - 100);
                    int auth = map_win_auth(n.dot11DefaultAuthAlgorithm);

                    auto it = std::find_if(found.begin(), found.end(), [&](const SimWifiNet& x) {
                        return x.ssid == ssid;
                    });
                    if (it != found.end()) {
                        if (rssi > it->rssi) it->rssi = rssi;
                    } else {
                        found.push_back({ ssid, rssi, auth });
                    }
                }
                WlanFreeMemory(pNetList);
            }
            std::sort(found.begin(), found.end(), [](const SimWifiNet& a, const SimWifiNet& b) {
                return a.rssi > b.rssi;
            });
        } else {
            printf("[SIM WIFI] No se detecto adaptador Wi-Fi activo.\n");
            fflush(stdout);
        }
        if (pIfList) WlanFreeMemory(pIfList);
        WlanCloseHandle(hClient, nullptr);
    }

    ensure_wifi_mtx();
    SDL_LockMutex(g_wifi_mtx);
    g_wifi_nets = std::move(found);
    g_scan_state = (int16_t)g_wifi_nets.size();
    g_scan_running = false;
    SDL_UnlockMutex(g_wifi_mtx);
}

static int SDLCALL wifi_scan_thread(void*) {
    run_win_wifi_scan(g_scan_show_hidden);
    return 0;
}

int16_t sim_wifi_scan_start(bool async, bool show_hidden) {
    ensure_wifi_mtx();
    if (g_scan_running) return -1; // WIFI_SCAN_RUNNING
    g_scan_show_hidden = show_hidden;
    g_scan_running = true;
    g_scan_state = -1;

    if (async) {
        SDL_Thread* th = SDL_CreateThread(wifi_scan_thread, "sim_wifi", nullptr);
        if (th) {
            SDL_DetachThread(th);
            return -1;
        }
    }
    run_win_wifi_scan(show_hidden);
    return g_scan_state;
}

int16_t sim_wifi_scan_complete() {
    return g_scan_state;
}

void sim_wifi_scan_delete() {
    ensure_wifi_mtx();
    SDL_LockMutex(g_wifi_mtx);
    g_wifi_nets.clear();
    if (!g_scan_running) g_scan_state = -2;
    SDL_UnlockMutex(g_wifi_mtx);
}

void sim_wifi_get_ssid(int idx, char* out, size_t max_len) {
    if (!out || max_len == 0) return;
    out[0] = '\0';
    ensure_wifi_mtx();
    SDL_LockMutex(g_wifi_mtx);
    if (idx >= 0 && idx < (int)g_wifi_nets.size()) {
        strncpy(out, g_wifi_nets[idx].ssid.c_str(), max_len - 1);
        out[max_len - 1] = '\0';
    }
    SDL_UnlockMutex(g_wifi_mtx);
}

int32_t sim_wifi_get_rssi(int idx) {
    int32_t r = -100;
    ensure_wifi_mtx();
    SDL_LockMutex(g_wifi_mtx);
    if (idx >= 0 && idx < (int)g_wifi_nets.size()) r = g_wifi_nets[idx].rssi;
    SDL_UnlockMutex(g_wifi_mtx);
    return r;
}

int sim_wifi_get_auth(int idx) {
    int a = 3;
    ensure_wifi_mtx();
    SDL_LockMutex(g_wifi_mtx);
    if (idx >= 0 && idx < (int)g_wifi_nets.size()) a = g_wifi_nets[idx].auth;
    SDL_UnlockMutex(g_wifi_mtx);
    return a;
}

#endif // SIMULATOR
