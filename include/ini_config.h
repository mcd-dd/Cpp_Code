#ifndef INIHANDLER_H
#define INIHANDLER_H

#include <string>
#include <unordered_map>

class INIHandler {
public:
    INIHandler(const std::string& filename);
    
    template<typename T>
    T get(const std::string& section, const std::string& key) const;

    template<typename T>
    void set(const std::string& section, const std::string& key, const T& value);

    void save() const;

private:
    std::string filename_;
    std::unordered_map<std::string, std::unordered_map<std::string, std::string>> data_;

    void load();
};

#endif // INIHANDLER_H
