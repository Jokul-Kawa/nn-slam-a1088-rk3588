#include <fstream>
#include <iostream>
#include <vector>
#include <mutex>
#include <cstring>
#include <sstream>
#include "carina_ft60.h"
#ifndef WIN32
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>

#else
#include <conio.h>
#endif

using namespace std;

#ifndef WIN32
bool kbhit()
{
    termios term;
    tcgetattr(0, &term);

    termios term2 = term;
    term2.c_lflag &= ~ICANON;
    tcsetattr(0, TCSANOW, &term2);

    int byteswaiting;
    ioctl(0, FIONREAD, &byteswaiting);

    tcsetattr(0, TCSANOW, &term);

    return byteswaiting > 0;
}
#endif

int main(int argc, char **argv) {
    std::mutex image_mtx;
    double image_ts = -1;

    std::mutex imu_mtx;
    std::vector<float> imu_data;
    double imu_ts = -1;

    std::mutex vsync_mtx;
    double vsync_ts = -1;

    std::mutex pose_mtx;
    float pose_data[32] = {0,};
    double pose_ts = -1;

    std::string custom_config_path = "./custom_config.yaml";
    std::string custom_config;
    std::ifstream configFile(custom_config_path, ios::in);
    if (configFile.is_open()) {
        std::stringstream buffer;
        buffer << configFile.rdbuf();
        configFile.close();
        custom_config = buffer.str();
    }

    carina_ft60_init("", custom_config, "./database.bin");
    carina_ft60_start(
            [&](float *pose, double ts) {
                std::lock_guard<std::mutex> auto_lock(pose_mtx);
                memcpy(pose_data, pose, sizeof(float) * 32);
                pose_ts = ts;
            },
            [&](double ts) {
                std::lock_guard<std::mutex> auto_lock(vsync_mtx);
                vsync_ts = ts;
            },
            [&](const std::vector<float> &imu, double ts) {
                std::lock_guard<std::mutex> auto_lock(imu_mtx);
                imu_data = imu;
                imu_ts = ts;
            },
            [&](const char *left, const char *right, double ts, int w, int h) {
                std::lock_guard<std::mutex> auto_lock(image_mtx);
                image_ts = ts;
            });
    carina_ft60_resume();

    char c;
    while (1) {
        {
            std::lock_guard<std::mutex> auto_lock(pose_mtx);
            if (pose_ts > 0) {
                std::cout << "pose ts: " << pose_ts << " pose: " <<
                          pose_data[12] << "\t" << pose_data[13]
                          << "\t" << pose_data[14] << std::endl;
                pose_ts = -1;
            }
        }

        {
            std::lock_guard<std::mutex> auto_lock(imu_mtx);
            if (imu_ts > 0) {
                std::cout << "imu ts: " << imu_ts << " data: " <<
                          imu_data[0] << ", " << imu_data[1] << ", " << imu_data[2] << ", " <<
                          imu_data[3] << ", " << imu_data[4] << ", " << imu_data[5] << std::endl;
                imu_ts = -1;
            }
        }

        {
            std::lock_guard<std::mutex> auto_lock(vsync_mtx);
            if (vsync_ts > 0) {
                std::cout << "vsync ts: " << vsync_ts << std::endl;
                vsync_ts = -1;
            }
        }

        {
            std::lock_guard<std::mutex> auto_lock(image_mtx);
            if (image_ts > 0) {
                std::cout << "image_ts ts: " << image_ts << std::endl;
                image_ts = -1;
            }
        }

#ifndef WIN32
        if (kbhit())
        {
            c = fgetc(stdin);
            cout << endl;
            if (c == 'q')
                break;
        }
#else
        if (_kbhit())
        {
            c = _getch();
            cout << endl;
            if (c == 'q')
                break;
        }
#endif
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    carina_ft60_pause();
    carina_ft60_stop();
    carina_ft60_release();
    return EXIT_SUCCESS;
}