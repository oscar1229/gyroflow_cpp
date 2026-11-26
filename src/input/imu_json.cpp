// SPDX-License-Identifier: GPL-3.0-or-later
#include "input/imu_json.hpp"
#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace eis {

namespace {

void expect(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(std::string("IMU JSON: ") + message);
}

double number(const nlohmann::json &value) {
    expect(value.is_number(), "expected a number");
    auto n = value.get<double>();
    expect(std::isfinite(n), "expected a finite number");
    return n;
}

// Only reads up to the next delimiter, even when the whole array is on one line.
std::string read_field(std::istream &file, char delimiter, size_t limit) {
    std::string text;
    char ch;
    while (file.get(ch)) {
        if (ch == delimiter)
            return text;
        expect(text.size() < limit, "sample field is too long");
        text += ch;
    }
    throw std::runtime_error("IMU JSON: incomplete sample");
}

} // namespace

ImuJsonReader::ImuJsonReader(const std::filesystem::path &path) : file_(path) {
    if (!file_)
        throw std::runtime_error("Cannot open IMU JSON: " + path.string());
    expect((file_ >> std::ws).get() == '[', "expected an array of samples");
}

std::optional<ImuSample> ImuJsonReader::read_through(double cutoff_ms) {
    if (ended_)
        return {};

    if (!pending_time_) {
        int token = (file_ >> std::ws).get();
        if (token == ']') {
            expect(previous_time_.has_value(), "sample array is empty");
            expect((file_ >> std::ws).peek() == std::char_traits<char>::eof() && !file_.bad(),
                   "extra data after sample array");
            ended_ = true;
            return {};
        }
        if (previous_time_) {
            expect(token == ',', "expected a comma between samples");
            token = (file_ >> std::ws).get();
        }
        expect(token == '[', "expected a sample array");
        pending_time_ = number(nlohmann::json::parse(read_field(file_ >> std::ws, ',', 64)));
        expect(!previous_time_ || *pending_time_ > *previous_time_, "timestamps must increase");
    }

    if (*pending_time_ > cutoff_ms)
        return {};

    auto values = nlohmann::json::parse("[" + read_field(file_, ']', 4096) + "]");
    expect(values.size() == 6, "expected [time_ms, gx, gy, gz, ax, ay, az]");
    ImuSample sample{*pending_time_,
                     {number(values[0]), number(values[1]), number(values[2])},
                     {number(values[3]), number(values[4]), number(values[5])}};
    previous_time_ = pending_time_;
    pending_time_.reset();
    return sample;
}

} // namespace eis
