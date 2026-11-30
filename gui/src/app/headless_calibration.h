#pragma once

#include <charconv>
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace calibration_workbench
{
inline constexpr auto OBSERVATION_VALIDATION_ARGUMENTS = " --validate-only config.yaml observations.yaml report.csv "
                                                         "[--min-usable-observations N]\n";

inline std::optional<std::size_t> parseObservationValidationMinimum(int argc, char** argv)
{
  if (argc != 5 && argc != 7)
    return std::nullopt;

  constexpr std::string_view minimum_flag = "--min-usable-observations";
  const std::string_view report_path = argv[4];
  if (report_path.empty() || report_path == minimum_flag)
    return std::nullopt;
  if (argc == 5)
    return 1;
  if (std::string_view(argv[5]) != minimum_flag)
    return std::nullopt;

  const std::string_view value = argv[6];
  const auto* end = value.data() + value.size();
  std::size_t minimum = 0;
  const auto parsed = std::from_chars(value.data(), end, minimum);
  if (parsed.ec != std::errc{} || parsed.ptr != end || minimum == 0)
    return std::nullopt;
  return minimum;
}

struct HeadlessOutputArguments
{
  int positional_argc;
  const char* observation_report;
};

inline std::optional<HeadlessOutputArguments> parseHeadlessOutputArguments(int argc, char** argv, int max_argc)
{
  HeadlessOutputArguments output{ argc, nullptr };
  for (int i = 2; i < argc; ++i)
  {
    const std::string_view argument(argv[i]);
    if (argument.substr(0, 2) != "--")
      continue;

    if (argument != "--observation-report" || i != argc - 2)
      return std::nullopt;

    const std::string_view report_path(argv[i + 1]);
    if (report_path.empty() || report_path.substr(0, 2) == "--")
      return std::nullopt;

    output = { i, argv[i + 1] };
    break;
  }

  if (output.positional_argc < 5 || output.positional_argc > max_argc)
    return std::nullopt;
  return output;
}

inline void validateObservationReportPath(const char* report_path, const char* const* begin, const char* const* end)
{
  if (!report_path)
    return;

  const auto report = std::filesystem::weakly_canonical(std::filesystem::absolute(report_path));
  for (auto path = begin; path != end; ++path)
  {
    if (report == std::filesystem::weakly_canonical(std::filesystem::absolute(*path)))
      throw std::runtime_error("Observation report path must differ from configuration, observation, and result paths");
  }
}
template <typename Widget>
int runObservationValidation(Widget& widget, char** argv, std::size_t minimum)
{
  try
  {
    validateObservationReportPath(argv[4], argv + 2, argv + 4);
    widget.loadConfig(argv[2]);
    widget.loadObservations(argv[3]);
    widget.validateObservationOutputPaths(nullptr, nullptr, argv[4]);
    const auto usable = widget.validateObservations();
    widget.saveObservationReport(argv[4]);
    if (usable < minimum)
    {
      if (minimum == 1)
        std::cerr << "No usable observations for calibration\n";
      else
        std::cerr << "Usable observation count " << usable << " is below the required minimum of " << minimum << '\n';
      return 1;
    }

    std::cout << "Usable observations: " << usable << '\n';
    return 0;
  }
  catch (const std::exception& ex)
  {
    std::cerr << "Validation error: " << ex.what() << '\n';
    return 1;
  }
}
}  // namespace calibration_workbench
