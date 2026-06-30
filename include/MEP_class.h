#ifndef MEP_CLASS
#define MEP_CLASS

#include <string>
#include <vector>

class MEP_class
{
public:
    double regression_coef[15][24];
    double weightings_baseline[4][15];
    double gaussXP[200][4];
    double weightings[4][15];
    double mep[200][15];

    MEP_class();

    void importRegression_coef();
    void importXP();
    void importBaseline();

    // Map gait phase [-pi, +pi] to table index [0..199]
    static int rad2idx(double gaitPhaseRad);

    // Translate CEINMS muscle name to MEP model name
    static std::string getMEPName(const std::string& ceinmsName);

    void calcWeightings(int elevation, int speed);
    void calcMEP(int elevation, int speed);
    void calcMEP_RT(int elevation, int speed, int gaitIdx, const std::vector<std::string>& ceinmsNames);

    int    getMuscle_Index(std::string muscle);
    double getMEP(int gaitCycle, std::string muscle);

    // column index into regression_coef for a given condition/component/value
    int w_pointer(std::string cond, int comp, int val);

    void saveXP();
    void saveWeightings();
    void saveMEP();
    void saveData(double data[]);
};

#endif
