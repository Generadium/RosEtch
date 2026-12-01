#include "rosetch_rviz/remote_commands.hpp"
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 2) return 1;
  std::string mode = argv[1];
  if (mode == "discovery") std::cout << rosetch_rviz::discoveryProgram().toStdString();
  else if (mode == "cleanup") std::cout << rosetch_rviz::cleanupProgram().toStdString();
  else if (mode == "startup") std::cout << rosetch_rviz::startupCommand(rosetch_rviz::Config{}, "/maps/lab 'west'; $(false).yaml", "test-session").toStdString();
  else return 1;
}
