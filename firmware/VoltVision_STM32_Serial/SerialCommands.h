#pragma once
void print_help();
void print_status();
void read_serial();
void discard_pending_commands();
bool parse_number(const char *text, float &value);
