#include <unistd.h>
#include <iostream>
#include <sstream>
#include <string>
#include <chrono>
#include <thread>
#include <cstring>
#include <arpa/inet.h>
#include <sys/socket.h>
#include "mock_imu.h"

#define TARGET_IP "127.0.0.1"    // Unreal Engine çalıştığı IP (localhost için)
#define TARGET_PORT 5005         // Unreal'ın dinlediği UDP portu

std::string generateJSON(const MockIMU& imu) {
    std::ostringstream ss;
    ss << "{";
    ss << "\"yaw\":" << imu.getYaw() << ",";
    ss << "\"pitch\":" << imu.getPitch() << ",";
    ss << "\"roll\":" << imu.getRoll() << ",";
    ss << "\"ax\":" << imu.getAccelX() << ",";
    ss << "\"ay\":" << imu.getAccelY() << ",";
    ss << "\"az\":" << imu.getAccelZ();
    ss << "}";
    return ss.str();
}

int main() {
    // UDP soket oluştur
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::cerr << "Socket creation failed!" << std::endl;
        return 1;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(TARGET_PORT);
    inet_pton(AF_INET, TARGET_IP, &addr.sin_addr);

    MockIMU imu;

    while (true) {
        imu.update();
        std::string jsonData = generateJSON(imu);
        int sent = sendto(sock, jsonData.c_str(), jsonData.size(), 0,
                          (sockaddr*)&addr, sizeof(addr));

        if (sent < 0) {
            std::cerr << "Send failed!" << std::endl;
        } else {
            std::cout << "Sent: " << jsonData << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50)); // 50ms bekle
    }

    close(sock);
    return 0;
}
