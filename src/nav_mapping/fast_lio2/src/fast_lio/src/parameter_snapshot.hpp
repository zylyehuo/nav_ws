#pragma once

#include <fstream>
#include <rclcpp/parameter.hpp>
#include <nlohmann/json.hpp>

namespace fastlio {
inline void save_parameter_snapshot(const std::string &path, const std::vector<rclcpp::Parameter> &parameters) {
    // JSON is also valid YAML; this preserves 0.0 versus 0 and quotes strings
    // such as "true", so ROS can reload the original parameter types.
    nlohmann::json document;
    auto &values = document["/**"]["ros__parameters"];
    for (const auto &parameter : parameters) {
        const auto &name = parameter.get_name();
        using Type = rclcpp::ParameterType;
        switch (parameter.get_type()) {
            case Type::PARAMETER_BOOL: values[name] = parameter.as_bool(); break;
            case Type::PARAMETER_INTEGER: values[name] = parameter.as_int(); break;
            case Type::PARAMETER_DOUBLE: values[name] = parameter.as_double(); break;
            case Type::PARAMETER_STRING: values[name] = parameter.as_string(); break;
            case Type::PARAMETER_BYTE_ARRAY: values[name] = parameter.as_byte_array(); break;
            case Type::PARAMETER_BOOL_ARRAY: values[name] = parameter.as_bool_array(); break;
            case Type::PARAMETER_INTEGER_ARRAY: values[name] = parameter.as_integer_array(); break;
            case Type::PARAMETER_DOUBLE_ARRAY: values[name] = parameter.as_double_array(); break;
            case Type::PARAMETER_STRING_ARRAY: values[name] = parameter.as_string_array(); break;
            case Type::PARAMETER_NOT_SET: break;
        }
    }
    std::ofstream out(path);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << document.dump(2) << '\n';
    out.close();
}
}  // namespace fastlio
