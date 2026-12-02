// Copy this file to secrets.h (which git ignores) and fill it in.
#pragma once

// The network the box joins: your home Wi-Fi, a phone hotspot, or the
// in-car computer's access point (Raspberry Pi / Jetson).
#define WIFI_SSID "your-wifi"
#define WIFI_PASS "your-wifi-password"

// If that network isn't in range, the box runs its own access point.
#define AP_SSID "aac-car"
#define AP_PASS "change-me-123"  // at least 8 characters

// Reachable as http://aac.local/ on most networks.
#define HOSTNAME "aac"

// Every API call must carry this token. Make it long and random, e.g.
//   python3 -c "import secrets; print(secrets.token_urlsafe(24))"
// and put the same value in aac.yaml on the computer running the MCP server.
#define API_TOKEN "change-this-token"
