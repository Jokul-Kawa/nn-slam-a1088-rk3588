#include "RuntimeOptions.h"

#include <cstdlib>
#include <sstream>

namespace carina_a1088 {

namespace {

void SetError(std::string* error, const std::string& message) {
    if (error) {
        *error = message;
    }
}

}  // namespace

bool ParseRuntimeOptions(int argc, char** argv, RuntimeOptions* options, std::string* error) {
    if (!options) {
        SetError(error, "options pointer is null");
        return false;
    }

    if (argc < 5) {
        SetError(error, "missing required positional arguments");
        return false;
    }

    RuntimeOptions parsed;
    parsed.vocabulary_path = argv[1];
    parsed.settings_path = argv[2];
    parsed.carina_config_path = argv[3];
    parsed.carina_database_path = argv[4];

    for (int i = 5; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--no-preview") {
            parsed.show_preview = false;
        } else if (arg == "--no-viewer") {
            parsed.use_viewer = false;
        } else if (arg == "--preview-every") {
            if (i + 1 >= argc) {
                SetError(error, "--preview-every requires a positive integer value");
                return false;
            }
            char* end = nullptr;
            const long value = std::strtol(argv[++i], &end, 10);
            if (*argv[i] == '\0' || *end != '\0' || value < 1 || value > 1000000) {
                SetError(error, "--preview-every requires a positive integer value");
                return false;
            }
            parsed.preview_every = static_cast<int>(value);
        } else {
            SetError(error, "unknown option: " + arg);
            return false;
        }
    }

    *options = parsed;
    if (error) {
        error->clear();
    }
    return true;
}

std::string RuntimeUsage(const char* program) {
    std::ostringstream out;
    out << "Usage: " << program
        << " path_to_vocabulary path_to_settings path_to_carina_config path_to_carina_database"
        << " [--no-preview] [--preview-every N] [--no-viewer]";
    return out.str();
}

}  // namespace carina_a1088
