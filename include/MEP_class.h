#ifndef MEP_CLASS
#define MEP_CLASS

#include <vector>

class MEP_class
{
	 public:
		double regression_coef[15][24];
		double weightings_baseline[4][15];
		
		/* import the data from text files */
		void importRegression_coef();
		void importXP();
		void importBaseline();

		double gaussXP[200][4];
		double weightings[4][15];
		double mep[200][15];
		
		MEP_class();
		
		/* Gait Phase Mapping (Rad to idx) */ 
		// Map wrapped gait phase in radians [-pi, +pi] to table index [0..199]
		static int rad2idx(double gaitPhaseRad);
		// Get all 15 muscle values at a given gait index
		// void getMEP_all(int gaitCycle, double out15[15]);

		/* For interfacing with CEINMS-RT*/
		static std::string getMEPName(const std::string& ceinmsName);
		static std::vector<int> mepMuscleIdx; 
		// void buildMuscleIndex(const std::vector<std::string>& ceinmsNames);

		/* calculates the model data for all walking cycle */
		void calcWeightings(int elevation, int speed);
		void calcMEP(int elevation, int speed);
		void calcMEP_RT(int elevation, int speed, int gaitIdx, const std::vector<std::string>& ceinmsNames); 
		
        int getMuscle_Index(std::string muscle);
		double getMEP(int gaitCycle, std::string muscle);
		
		/* Gets the pointer to the const for the value (val = 1,2,3),
		 * component (comp = 1,2,3,4), cond ("elevation", "speed") */
		int w_pointer(std::string cond, int comp, int val);
		
		/* Save the output of the model in text files */
		//void saveMEP();
		void saveXP();
		void saveWeightings();
		void saveMEP();
		//void saveWeights();
		void saveData(double data[]);
    
};

#endif
