#include "../include/ini_config.h"
#include <fstream>
#include <sstream>
#include <stdexcept>

INIHandler::INIHandler(const std::string& filename) : filename_(filename) {
    load();
}

void INIHandler::load() {
    std::ifstream file(filename_);
    if (!file) throw std::runtime_error("Failed to open INI file.");

    std::string line, section;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == ';' || line[0] == '#') continue;

        if (line.front() == '[' && line.back() == ']') {
            section = line.substr(1, line.size() - 2);
        } else {
            std::istringstream ss(line);
            std::string key, value;
            if (std::getline(ss, key, '=') && std::getline(ss, value)) {
                data_[section][key] = value;
            }
        }
    }
}

void INIHandler::save() const {
    std::ofstream out(filename_);
    for (const auto& [section, kv] : data_) {
        out << "[" << section << "]\n";
        for (const auto& [key, value] : kv) {
            out << key << "=" << value << "\n";
        }
        out << "\n";
    }
}

template<typename T>
T INIHandler::get(const std::string& section, const std::string& key) const {
    auto secIt = data_.find(section);
    if (secIt == data_.end()) throw std::runtime_error("Section not found");
    auto keyIt = secIt->second.find(key);
    if (keyIt == secIt->second.end()) throw std::runtime_error("Key not found");

    std::istringstream iss(keyIt->second);
    T value;
    iss >> std::boolalpha >> value;
    return value;
}

template<typename T>
void INIHandler::set(const std::string& section, const std::string& key, const T& value) {
    std::ostringstream oss;
    oss << std::boolalpha << value;
    data_[section][key] = oss.str();
    save();
}

// Explicit instantiations
template int INIHandler::get<int>(const std::string&, const std::string&) const;
template double INIHandler::get<double>(const std::string&, const std::string&) const;
template float INIHandler::get<float>(const std::string&, const std::string&) const;
template bool INIHandler::get<bool>(const std::string&, const std::string&) const;
template std::string INIHandler::get<std::string>(const std::string&, const std::string&) const;

template void INIHandler::set<int>(const std::string&, const std::string&, const int&);
template void INIHandler::set<double>(const std::string&, const std::string&, const double&);
template void INIHandler::set<float>(const std::string&, const std::string&, const float&);
template void INIHandler::set<bool>(const std::string&, const std::string&, const bool&);
template void INIHandler::set<std::string>(const std::string&, const std::string&, const std::string&);
