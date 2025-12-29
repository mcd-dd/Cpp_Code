#ifndef INIREADER_H
#define INIREADER_H

#include <string>
#include <map>
#include <vector>

class INIReader {
public:
    explicit INIReader(const std::string& filename);

    int ParseError() const;

    std::string Get(const std::string& section, const std::string& name, const std::string& default_value) const;

    std::vector<std::string> Sections() const;
    std::vector<std::string> GetKeys(const std::string& section) const;
    

private:
    int error;
    std::map<std::string, std::map<std::string, std::string>> _values;

    void parse(const std::string& filename);
    static std::string trim(const std::string& s);
};

#endif // INIREADER_H
