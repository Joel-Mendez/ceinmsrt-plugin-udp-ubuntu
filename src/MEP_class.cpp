#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>
#include <iostream>
#include <cmath>
#include <locale.h>
#include "MEP_class.h"

MEP_class::MEP_class()
{
    setlocale(LC_NUMERIC, "C");
    importRegression_coef();
    importXP();
    importBaseline();
}

void MEP_class::importXP()
{
    try {
        std::ifstream data("dat/gaussXP.txt");
        std::cout << "importing XP\n";
        // File layout: 4 rows (components) × 200 cols (samples)
        // Memory layout: gaussXP[200][4] — accessed as gaussXP[sample][comp]
        // Deliberate transpose: store gaussXP[col][row] = gaussXP[sample][comp]
        int i = 0;
        std::string line;
        while (std::getline(data, line)) {
            std::stringstream ss(line);
            std::string cell;
            int j = 0;
            while (std::getline(ss, cell, ','))
                gaussXP[j++][i] = std::atof(cell.c_str());
            i++;
        }
    } catch (std::ifstream::failure& e) {
        std::cerr << "importXP: " << e.what() << "\n";
    }
}

void MEP_class::importRegression_coef()
{
    try {
        std::ifstream data("dat/regression.txt");
        std::cout << "importing regression\n";
        int i = 0;
        std::string line;
        while (std::getline(data, line)) {
            std::stringstream ss(line);
            std::string cell;
            int j = 0;
            while (std::getline(ss, cell, ','))
                regression_coef[i][j++] = std::atof(cell.c_str());
            i++;
        }
    } catch (std::ifstream::failure& e) {
        std::cerr << "importRegression_coef: " << e.what() << "\n";
    }
}

void MEP_class::importBaseline()
{
    try {
        std::ifstream data("dat/baseline.txt");
        std::cout << "importing baseline\n";
        // File layout: 15 rows (muscles) × 4 cols (components)
        // Memory layout: weightings_baseline[4][15] — accessed as [comp][muscle]
        // Deliberate transpose: store weightings_baseline[col][row] = [comp][muscle]
        int i = 0;
        std::string line;
        while (std::getline(data, line)) {
            std::stringstream ss(line);
            std::string cell;
            int j = 0;
            while (std::getline(ss, cell, ','))
                weightings_baseline[j++][i] = std::atof(cell.c_str());
            i++;
        }
    } catch (std::ifstream::failure& e) {
        std::cerr << "importBaseline: " << e.what() << "\n";
    }
}

int MEP_class::rad2idx(double gaitPhaseRad)
{
    const double PI = 3.14159265358979323846;
    double phase01 = (gaitPhaseRad + PI) / (2.0 * PI);
    if (phase01 < 0.0) phase01 = 0.0;
    if (phase01 > 1.0) phase01 = 1.0;
    int idx = (int)(phase01 * 199.0 + 0.5);
    if (idx < 0)   idx = 0;
    if (idx > 199) idx = 199;
    return idx;
}

// Compute weightings[4][15] for a given (elevation, speed) condition.
// Each weighting is a quadratic regression in elevation and speed, offset so
// that (elevation=0, speed=3) matches the stored baseline exactly.
void MEP_class::calcWeightings(int elevation, int speed)
{
    for (int comp = 1; comp <= 4; comp++) {
        for (int musc = 1; musc <= 15; musc++) {
            // Baseline correction at (elev=0, speed=3)
            double elev_base = regression_coef[musc-1][w_pointer("elevation", comp, 1)] * 0.0 * 0.0
                             + regression_coef[musc-1][w_pointer("elevation", comp, 2)] * 0.0
                             + regression_coef[musc-1][w_pointer("elevation", comp, 3)];
            double speed_base = regression_coef[musc-1][w_pointer("speed", comp, 1)] * 9.0
                              + regression_coef[musc-1][w_pointer("speed", comp, 2)] * 3.0
                              + regression_coef[musc-1][w_pointer("speed", comp, 3)];
            double correction = elev_base + speed_base;

            // Weighting at current (elevation, speed)
            double elev_term = regression_coef[musc-1][w_pointer("elevation", comp, 1)] * elevation * elevation
                             + regression_coef[musc-1][w_pointer("elevation", comp, 2)] * elevation
                             + regression_coef[musc-1][w_pointer("elevation", comp, 3)];
            double speed_term = regression_coef[musc-1][w_pointer("speed", comp, 1)] * speed * speed
                              + regression_coef[musc-1][w_pointer("speed", comp, 2)] * speed
                              + regression_coef[musc-1][w_pointer("speed", comp, 3)];

            double w = weightings_baseline[comp-1][musc-1] + elev_term + speed_term - correction;
            weightings[comp-1][musc-1] = (w < 0.0) ? 0.0 : w;
        }
    }
}

int MEP_class::w_pointer(std::string cond, int comp, int val)
{
    if (cond == "elevation") return (comp - 1) * 3 + val - 1;
    if (cond == "speed")     return (comp - 1) * 3 + 12 + val - 1;
    return -1;
}

// Compute full MEP table [200][15] for offline use.
void MEP_class::calcMEP(int elevation, int speed)
{
    calcWeightings(elevation, speed);
    for (int i = 0; i < 200; i++) {
        for (int musc = 0; musc < 15; musc++) {
            mep[i][musc] = 0;
            for (int comp = 0; comp < 4; comp++)
                mep[i][musc] += gaussXP[i][comp] * weightings[comp][musc];
        }
    }
}

// Real-time variant: compute MEP only at gaitIdx for the named muscles.
void MEP_class::calcMEP_RT(int elevation, int speed, int gaitIdx, const std::vector<std::string>& ceinmsNames)
{
    calcWeightings(elevation, speed);
    for (const auto& name : ceinmsNames) {
        int muscIdx = getMuscle_Index(getMEPName(name));
        if (muscIdx < 0) continue;
        mep[gaitIdx][muscIdx] = 0;
        for (int comp = 0; comp < 4; comp++)
            mep[gaitIdx][muscIdx] += gaussXP[gaitIdx][comp] * weightings[comp][muscIdx];
    }
}

std::string MEP_class::getMEPName(const std::string& ceinmsName)
{
    if (ceinmsName == "rect_fem_r" || ceinmsName == "rect_fem_l") return "RFem";
    if (ceinmsName == "bifemlh_r"  || ceinmsName == "bifemlh_l")  return "BFem";
    if (ceinmsName == "semimem_r"  || ceinmsName == "semimem_l")  return "Semi";
    return "";
}

int MEP_class::getMuscle_Index(std::string muscle)
{
    if (muscle == "TA")      return 0;
    if (muscle == "Sol")     return 1;
    if (muscle == "Per")     return 2;
    if (muscle == "VastLat") return 3;
    if (muscle == "VastMed") return 4;
    if (muscle == "RFem")    return 5;
    if (muscle == "Sar")     return 6;
    if (muscle == "Add")     return 7;
    if (muscle == "GlutMed") return 8;
    if (muscle == "TFL")     return 9;
    if (muscle == "GastLat") return 10;
    if (muscle == "GastMed") return 11;
    if (muscle == "BFem")    return 12;
    if (muscle == "Semi")    return 13;
    if (muscle == "GlutMax") return 14;
    return -1;
}

double MEP_class::getMEP(int gaitCycle, std::string muscle)
{
    int idx = getMuscle_Index(muscle);
    if (idx < 0) return 0.0;
    return mep[gaitCycle][idx];
}

void MEP_class::saveXP()
{
    std::ofstream f("save/XP.txt");
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 200; j++)
            f << gaussXP[j][i] << ",";
        f << "\n";
    }
}

void MEP_class::saveWeightings()
{
    std::ofstream f("save/weightings.txt");
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 15; j++)
            f << weightings[j][i] << ",";
        f << "\n";
    }
}

void MEP_class::saveMEP()
{
    std::ofstream f("save/mep.txt");
    for (int j = 0; j < 200; j++) {
        for (int i = 0; i < 15; i++)
            f << mep[j][i] << ",";
        f << "\n";
    }
}

void MEP_class::saveData(double data[])
{
    std::ofstream f("save/data_out.txt");
    for (int i = 0; i < 400; i++)
        f << data[i] << ",";
    f << "\n";
}
