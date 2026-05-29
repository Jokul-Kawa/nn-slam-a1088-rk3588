#ifndef CARINA_A1088_RUNTIME_OPTIONS_H
#define CARINA_A1088_RUNTIME_OPTIONS_H

#include <string>

namespace carina_a1088 {

struct RuntimeOptions {
    std::string vocabulary_path;
    std::string settings_path;
    std::string carina_config_path;
    std::string carina_database_path;
    bool use_viewer = true;
    bool show_preview = true;
    int preview_every = 1;
};

bool ParseRuntimeOptions(int argc, char** argv, RuntimeOptions* options, std::string* error);

std::string RuntimeUsage(const char* program);

}  // namespace carina_a1088

#endif  // CARINA_A1088_RUNTIME_OPTIONS_H
