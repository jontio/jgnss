#ifndef GNSS_GALILEO_E1_CODES_H
#define GNSS_GALILEO_E1_CODES_H

namespace gnss {

//Galileo E1-B (data) and E1-C (pilot) primary codes for PRNs 1..50 as hex
//strings of 1023 digits (4092 chips), the same hex as the Galileo OS SIS ICD.
//made by src/tools/make_galileo_e1_codes.m. bit 1 = chip +1, bit 0 = chip -1
extern const char *const galileo_e1b_codes_hex[50];
extern const char *const galileo_e1c_codes_hex[50];

}

#endif
