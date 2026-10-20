#include <iostream>

#include "cli.h"

int main(int argc, char** argv) {
  orbit::CliOptions options;
  std::string error;
  if (!orbit::parseArgs(argc, argv, options, error)) {
    std::cerr << "orbit: " << error << "\n\n" << orbit::usageText();
    return 2;
  }
  return orbit::runCli(options, std::cout, std::cerr);
}
