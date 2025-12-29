#include "Config.h"
#include <fstream>
#include <iostream>
#include <sstream>

// We'll use inih for parsing
#include "INIReader.h"  // Add this to your project

Config::Config(const std::string& filename) : file_name(filename) {}

void Config::write(const std::string& section, const std::string& param, const std::string& value) {
    std::map<std::string, std::map<std::string, std::string>> data;
    load_ini(data);

    data[section][param] = value;

    if (!save_ini(data)) {
        std::cerr << "Failed to write config file" << std::endl;
    } else {
        std::cout << "-------------*************" << std::endl;
    }
}

std::map<std::string, std::map<std::string, std::string>> Config::read() {
    std::map<std::string, std::map<std::string, std::string>> data;
    if (!load_ini(data)) {
        std::cerr << "Failed to read config file" << std::endl;
    } else {
        // Print config dictionary
        for (const auto& sec : data) {
            std::cout << "[" << sec.first << "]\n";
            for (const auto& kv : sec.second) {
                std::cout << kv.first << " = " << kv.second << "\n";
            }
            std::cout << std::endl;
        }
    }
    return data;
}

void Config::read_sections() {
    INIReader reader(file_name);
    if (reader.ParseError() < 0) {
        std::cerr << "Can't load " << file_name << std::endl;
        return;
    }

    auto sections = reader.Sections();
    for (const auto& section : sections) {
        std::cout << section << std::endl;
    }
}

void Config::read_params(const std::string& section) {
    INIReader reader(file_name);
    if (reader.ParseError() < 0) {
        std::cerr << "Can't load " << file_name << std::endl;
        return;
    }

    auto sections = reader.Sections();
    if (std::find(sections.begin(), sections.end(), section) == sections.end()) {
        std::cerr << "Section not found: " << section << std::endl;
        return;
    }

    auto keys = reader.GetKeys(section);
    for (const auto& key : keys) {
        std::cout << key << " = " << reader.Get(section, key, "") << std::endl;
    }
}

// Private helpers

bool Config::load_ini(std::map<std::string, std::map<std::string, std::string>>& out_data) {
    INIReader reader(file_name);
    if (reader.ParseError() < 0) {
        return false;
    }

    // Iterate over all sections
    for (const auto& section : reader.Sections()) {
        std::map<std::string, std::string> params;

        // Print the section name
        std::cout << "[" << section << "]" << std::endl;
        // Use the GetKeys method to retrieve all keys in the section
        auto keys = reader.GetKeys(section);
        for (const auto& key : keys) {
            std::string value = reader.Get(section, key, "");
            params[key] = value;
            std::cout << key << " = " << value << std::endl;
        }

        out_data[section] = params;
    }

    return true;
}


bool Config::save_ini(const std::map<std::string, std::map<std::string, std::string>>& data) {
    std::ofstream file(file_name);
    if (!file.is_open()) return false;

    for (const auto& sec : data) {
        file << "[" << sec.first << "]\n";
        for (const auto& kv : sec.second) {
            file << kv.first << "=" << kv.second << "\n";
        }
        file << "\n";
    }
    return true;
}

std::string Config::read(int param) const {
    auto it = data.find(param);
    if (it != data.end()) {
        return it->second;
    }
    throw std::runtime_error("Config parameter not found: " + std::to_string(param));
}
