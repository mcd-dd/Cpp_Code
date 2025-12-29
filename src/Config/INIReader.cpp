#include "INIReader.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cctype>

INIReader::INIReader(const std::string& filename) : error(0) {
    parse(filename);
}

int INIReader::ParseError() const {
    return error;
}

std::string INIReader::Get(const std::string& section, const std::string& name, const std::string& default_value) const {
    auto sec_it = _values.find(section);
    if (sec_it == _values.end()) return default_value;

    auto val_it = sec_it->second.find(name);
    if (val_it == sec_it->second.end()) return default_value;

    return val_it->second;
}

std::vector<std::string> INIReader::Sections() const {
    std::vector<std::string> result;
    for (const auto& pair : _values) {
        result.push_back(pair.first);
    }
    return result;
}

std::vector<std::string> INIReader::GetKeys(const std::string& section) const {
    std::vector<std::string> keys;
    auto it = _values.find(section);
    if (it != _values.end()) {
        for (const auto& kv : it->second) {
            keys.push_back(kv.first);
        }
    }
    return keys;
}

void INIReader::parse(const std::string& filename) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        error = -1;
        return;
    }

    std::string line, section;
    while (std::getline(file, line)) {
        line = trim(line);
        if (line.empty() || line[0] == ';' || line[0] == '#') continue;

        if (line.front() == '[' && line.back() == ']') {
            section = trim(line.substr(1, line.length() - 2));
        } else {
            auto eq_pos = line.find('=');
            if (eq_pos == std::string::npos) continue;

            std::string key = trim(line.substr(0, eq_pos));
            std::string value = trim(line.substr(eq_pos + 1));

            _values[section][key] = value;
        }
    }
}

std::string INIReader::trim(const std::string& s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    size_t end = s.find_last_not_of(" \t\r\n");

    if (start == std::string::npos || end == std::string::npos)
        return "";

    return s.substr(start, end - start + 1);
}
