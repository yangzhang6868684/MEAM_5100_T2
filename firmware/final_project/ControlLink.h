#pragma once
#include <WiFi.h>
#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <lwip/etharp.h>
#include <lwip/tcpip.h>

namespace ControlLink {
struct Peer {
  ip4_addr_t ip{};
  uint8_t mac[6]{};
  bool known = false;
};

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static Peer controller;
static bool disconnected = false;

// Runs on the TCP/IP thread. Reading the existing ARP entry sends no packets.
static void lookupPeer(void *context) {
  auto &peer = *static_cast<Peer *>(context);
  auto *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
  if (!ap) return;
  auto *iface = static_cast<netif *>(esp_netif_get_netif_impl(ap));
  eth_addr *mac = nullptr;
  const ip4_addr_t *ip = nullptr;
  if (iface && etharp_find_addr(iface, &peer.ip, &mac, &ip) >= 0) {
    memcpy(peer.mac, mac->addr, sizeof(peer.mac));
    peer.known = true;
  }
}

static void onDisconnect(arduino_event_id_t event, arduino_event_info_t info) {
  portENTER_CRITICAL(&mux);
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED || !controller.known ||
      memcmp(controller.mac, info.wifi_ap_stadisconnected.mac, sizeof(controller.mac)) == 0) {
    disconnected = true;
  }
  portEXIT_CRITICAL(&mux);
}

static void watch(bool apMode, IPAddress remote) {
  portENTER_CRITICAL(&mux);
  disconnected = false;
  controller.known = false;
  portEXIT_CRITICAL(&mux);
  if (!apMode) return;
  Peer peer;
  peer.ip.addr = static_cast<uint32_t>(remote);
  tcpip_callback_wait(lookupPeer, &peer);
  portENTER_CRITICAL(&mux);
  controller = peer;
  portEXIT_CRITICAL(&mux);
}

static bool lost() {
  portENTER_CRITICAL(&mux);
  const bool result = disconnected;
  portEXIT_CRITICAL(&mux);
  return result;
}
}
