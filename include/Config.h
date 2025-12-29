#ifndef CONFIG_H
#define CONFIG_H

#include <string>
#include <map>
#include <algorithm>
class Config {
public:
    explicit Config(const std::string& filename);

    // Write a parameter into a section
    void write(const std::string& section, const std::string& param, const std::string& value);

    // Read the whole INI structure into a nested map
    std::map<std::string, std::map<std::string, std::string>> read();

    // Read all section names
    void read_sections();

    // Read all parameters under a given section
    void read_params(const std::string& section);

    // Read a config value by integer key (external map, for HmiPacket compatibility)
    std::string read(int param) const;

private:
    std::string file_name;

    // Used for integer-based key access
    std::map<int, std::string> data;

    // Internal helpers
    bool load_ini(std::map<std::string, std::map<std::string, std::string>>& out_data);
    bool save_ini(const std::map<std::string, std::map<std::string, std::string>>& data);
};

#endif // CONFIG_H
