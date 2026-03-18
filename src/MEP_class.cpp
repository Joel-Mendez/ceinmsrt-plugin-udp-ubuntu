#include <fstream> //legge/scrive da file ifstream/ofstream
#include <sstream> //per passare righe CSV (i tre file letti sono valori separati da virgola)
#include <string>
#include <stdlib.h> //converte la stringa in double
#include <iostream>
#include <math.h>
#include <locale.h> //forza il punto decimale invece della virgola
#include "MEP_class.h"

using namespace std;

// costruttore

MEP_class::MEP_class()
{
	setlocale(LC_NUMERIC, "C");
	MEP_class::importRegression_coef();
	MEP_class::importXP();
	MEP_class::importBaseline();
}
	
void MEP_class::importXP() //carica gaussXP
{
    try
    {
        ifstream data("dat/gaussXP.txt");
        int i = 0; // contatore per le righe
        int j = 0; // contatore per le colonne
        string line;
        string cell;
        double cell_double = 0;
    
        cout << "importing XP" << endl;
        while (getline(data, line)) //getline legge riga intera dal file 
        {   
			
            stringstream lineStream(line); //lineStream permette di spezzare la riga
            string cell;
            while (getline(lineStream,cell,',')) //legge ciascun valore tra virgole
            {
				
                cell_double = atof(cell.c_str()); //corversione in double
                MEP_class::gaussXP[j][i] = cell_double; //! j i, qua sto caricando la matrice trasposta ?? check --> sarebbe gaussXP[i][j] --> in realtà coerente 
                //se nel file ogni riga è un campione 200(righe) e ogni colonna una componenete sarebbe naturale anzi i j --> stessa cosa in importBaseline
                //gaussXP.txt --> 4 righe x 200 colonne (4 righe quindi una per componente e 200 valori per riga), in mem voglio 200 4 perche dopo uso gaussXP[i][comp] --> dopo faccio j i dove i è riga del file = comp (0..3) e j = colonna del file = campione (0..199)
                j++;
                //cout << cell.c_str() << "--" << cell_double << endl;
            }
            i++;
            j = 0;
        }
        data.close();
    }
    catch(ifstream::failure e)
    {
        cout<< e.what() << endl;
    }
}

void MEP_class::importRegression_coef() //carica regression_coef
{
    try{
        ifstream data("dat/regression.txt"); //legge matrice coeff regressione
        //data.exceptions(ifstream::failbit | ifstream::badbit);
        int i = 0;
        int j = 0;
        string line;
        string cell;
        double cell_double = 0;
 
        cout << "importing regression " << endl;
        while (getline(data, line))
        {
            stringstream lineStream(line);
            string cell;
            while (getline(lineStream,cell,','))
            {
				
                cell_double = atof(cell.c_str());
                MEP_class::regression_coef[i][j] = cell_double; //matrice che contiene i coeff della regressione per ciascun muscolo e componente
                //riga è il muscolo e la colonna fa riferimento a quale coefficiente --> regression_coef[musc][coeff]
                j++;
               // cout << "reg entered" << endl;
            }
            i++;
            j = 0;
        }
        data.close();
    }
    catch(ifstream::failure e)
    {
        cout<< e.what() << endl;
    }
}

void MEP_class::importBaseline() //carica weightings_baseline
{
    try
    {
        ifstream data("dat/baseline.txt");
        //data.exceptions(ifstream::failbit | ifstream::badbit);
        int i = 0;
        int j = 0;
        string line;
        string cell;
        double cell_double = 0;
    
        cout << "importing baseline" << endl;
        while (getline(data, line))
        {
            stringstream lineStream(line);
            
            string cell;
            while (getline(lineStream,cell,','))
            {
                cell_double = atof(cell.c_str());
                MEP_class::weightings_baseline[j][i] = cell_double;
                //cout << j << " - " << cell_double << endl;
                j++;
                //cout << j << " - " << i << endl;
            }
            i++;
            j = 0;
        }
        data.close();
    }
    catch(ifstream::failure e)
    {
        cout<< e.what() << endl;
    }
}

int MEP_class::rad2idx(double gaitPhaseRad)
{
    const double PI = 3.14159265358979323846;
    // 1) map [-PI, +PI] -> [0, 1]
    double phase01 = (gaitPhaseRad + PI) / (2.0 * PI);
    // 2) clamp 
    if (phase01 < 0.0) phase01 = 0.0;
    if (phase01 > 1.0) phase01 = 1.0;
    // 3) map [0,1] -> [0..199] with rounding
    int idx = (int)(phase01 * 199.0 + 0.5);
    if (idx < 0) idx = 0;
    if (idx > 199) idx = 199;
    return idx;
}

// void MEP_class::getMEP_all(int gaitCycle, double out15[15])
// {
//     if (gaitCycle < 0) gaitCycle = 0;
//     if (gaitCycle > 199) gaitCycle = 199;
//     for (int m = 0; m < 15; ++m)
//         out15[m] = MEP_class::mep[gaitCycle][m];
// }

void MEP_class::calcWeightings(int elevation, int speed) //calcolo della matrice finale weightings [4][15] 
{
	double elevation_temp = 0.0; //valore della parabola in fz di elevation
	double speed_temp = 0.0; //valore della parabola in fz di speed
	double correction = 0.0 ; //"shift" per far tornare la baseline
	double constant = 0.0;	//usato per leggere i coeff uno alla volta
	// 4 componenti (le 4 primiitve) e 15 muscoli --> weightings [4][15]
    //elevation temp e speed temp sono due parabole: regressione quadratica in fz di elevation e speed
    //elevation: a_e *elevation^2 + b_e*elevation+ c_e
    //speed: a_s*speed^2+b_s*speed+c_s
    //a b c li prendiamo da regression_coeff e w_pointer
	for (int comp=1;comp<=4;comp++)
	{	
		for (int musc=1;musc<=15;musc++)
		{			
			/* get the correction value at baseline: elevation =0, speed = 3*/
            //calcolo dei termini per una condizione baseline fissa: elevation 0 e speed 3

			// cout << "Calculating Weights - Muscle: " << musc <<" Comp: "<< comp << endl;
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 1)];
			elevation_temp = constant*(0.0*0.0);
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 2)];
			elevation_temp += (constant)*0.0;
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 3)];
			elevation_temp += constant;
			
			
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 1)];
			speed_temp = constant*(3.0*3.0);
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 2)];
			speed_temp += (constant)*3.0;
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 3)];
			speed_temp += constant;
			
            
			correction = elevation_temp + speed_temp;  //serve a riallineare la regressione in modo che quando e=0 e v=3
            //i termini aggiunti siano esattamente correction
            //quindi baseline+...-correction=baseline. Quindi la baseline resta baseline nella condizione di rif

			
			/* get the weighting value */		
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 1)];
			elevation_temp = constant*(elevation*elevation);
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 2)];
			elevation_temp += (constant)*elevation;
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("elevation", comp, 3)];
			elevation_temp += constant;
			
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 1)];
			speed_temp = constant*(speed*speed);
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 2)];
			speed_temp += (constant)*speed;
			constant = MEP_class::regression_coef[musc-1][MEP_class::w_pointer("speed", comp, 3)];
			speed_temp += constant; 
					
			MEP_class::weightings[comp-1][musc-1] = 
				MEP_class::weightings_baseline[comp-1][musc-1] + 
				elevation_temp + speed_temp - correction;	
			
			/* Deals with negative values */		
			if (MEP_class::weightings[comp-1][musc-1] < 0)
				MEP_class::weightings[comp-1][musc-1] = 0; 
				
			//cout << " speed: " << speed_temp << " elevation: " << elevation_temp << endl;
			//cout << "baseline " << MEP_class::weightings_baseline[comp-1][musc-1] << endl;	
			//cout << "weighting: " << MEP_class::weightings[comp-1][musc-1]<< endl;
			
			//cin >> key;
		}
	}
}

int MEP_class::w_pointer(string cond, int comp, int val)
{
    //per ogni comp ci sono 3 coeff per elevation: val=1..3
    //comp1--> colonne 0,1,2
    //comp2--> colonne 3,4,5
	if (cond == "elevation")
	{
		return (comp-1)*3 + val-1;
	}
	
	if (cond == "speed")
    //per speed fa partire da offset 12
    //comp1-->12,13,14
    //comp2-->15,16,17
    	{
		return (comp-1)*3 + 12 + val-1;
	}
	
	return -1;
    //quindi ogni muscolo ha 24 coefficienti (12 per elevatione e 12 per speed (4 comp x 3))
}

void MEP_class::calcMEP(int elevation, int speed) //genera le curve per tutti i muscoli 
//comb lineare: per ogni campione i (0..199) del gait cycle e per ogni muscolo 
//mep(i,musc)=sum (0..3) gaussXP(i,comp)*weightings(comp,musc)

//calcMEP() genera mep[200][15]: per usarlo online serve un indice i derivato da gait phase ??
{
	MEP_class::calcWeightings(elevation, speed);
	for (int i=0;i<200; i++) // iterating through frame of gait cycle 
	{
		for (int musc=0;musc<15; musc++)
		{
			MEP_class::mep[i][musc] = 0; 
			for (int comp=0;comp<4;comp++)
			{
				MEP_class::mep[i][musc] += MEP_class::gaussXP[i][comp]*MEP_class::weightings[comp][musc];
			}
            //gaussXP[i][comp] valore del profilo gaussiano della componente comp al punto i 
            //weightings[comp][musc]=quanto quella comp contribusice a quel muscolo per la condizione (elev,speed)
            // OUTPUT: ho una curva di attivazione/excitation profile per ciascun muscolo lungo 200 punti 
		}
	}		
}

void MEP_class::calcMEP_RT(int elevation, int speed, int gaitIdx, const std::vector<std::string>& ceinmsNames) // input muscle index
{
	MEP_class::calcWeightings(elevation, speed);
    // for (int musc=0;musc<15; musc++) /// change to iterated through input 
    for (auto& name : ceinmsNames) 
    {   
        int muscIdx = 0;
        // std::cout<<"Name: "<<name<<std::endl;
        muscIdx = getMuscle_Index(getMEPName(name));
        // std::cout<<"Index: "<<muscIdx<<std::endl;
        MEP_class::mep[gaitIdx][muscIdx] = 0; 
        for (int comp=0;comp<4;comp++) // iterating through primitives
        {
            MEP_class::mep[gaitIdx][muscIdx] += MEP_class::gaussXP[gaitIdx][comp]*MEP_class::weightings[comp][muscIdx];
        }
    }	
}

int indexMuscle(string muscle)
{
	if (muscle == "TA") 
		return 1;
	else
		return 0;	
}

std::string MEP_class::getMEPName(const std::string& ceinmsName)
{
    if (ceinmsName == "rect_fem_r") return "RFem";
    if (ceinmsName == "bifemlh_r") return "BFem";
    if (ceinmsName == "semimem_r") return "Semi";
    if (ceinmsName == "rect_fem_l") return "RFem";
    if (ceinmsName == "bifemlh_l") return "BFem";
    if (ceinmsName == "semimem_l") return "Semi";
}

int MEP_class::getMuscle_Index(string muscle) //
{
    if (muscle == "TA")
    {
        return 0;
    } else if (muscle == "Sol")
    {
        return 1;
    } else if (muscle == "Per")
    {
        return 2;
    } else if (muscle == "VastLat")
    {
        return 3;
    } else if (muscle == "VastMed")
    {
        return 4;
    } else if (muscle == "RFem")
    {
        return 5;
    } else if (muscle == "Sar")
    {
        return 6;
    } else if (muscle == "Add")
    {
        return 7;
    } else if (muscle == "GlutMed")
    {
        return 8;
    } else if (muscle == "TFL")
    {
        return 9;
    } else if (muscle == "GastLat")
    {
        return 10;
    } else if (muscle == "GastMed")
    {
        return 11;
    } else if (muscle == "BFem")
    {
        return 12;
    } else if (muscle == "Semi")
    {
        return 13;
    } else if (muscle == "GlutMax")
    {
        return 14;
    }

}

double MEP_class::getMEP(int gaitCycle, string muscle)
{
    return MEP_class::mep[gaitCycle][getMuscle_Index(muscle)];
}

void getMEP_all(int gaitCycle, double* data)
{
	//memcpy(data, MEP_class::mep[gaitCycle][1], 15);
}

void MEP_class::saveXP()
{
	ostringstream sstream;
	string saveText = "";
		
	cout << "saving XP" << endl;
	for (int i=0; i<4; i++)
	{	
		for (int j=0;j<200; j++)
		{
			sstream << MEP_class::gaussXP[j][i] << ",";
		}
		sstream << endl;
	}
	saveText = sstream.str();
	ofstream saveFile ("save/XP.txt");
	saveFile << saveText; 
	
	saveFile.close();
}

void MEP_class::saveWeightings()
{
	ostringstream sstream;
	string saveText = "";
	
	cout << "saving weigthings" << endl;
	for (int i=0; i<4; i++)
	{	
		for (int j=0;j<15; j++)
		{
			sstream << MEP_class::weightings[j][i] << ","; //anche qua dovrebbe essere i j 
		}
		sstream << endl;
	}
	saveText = sstream.str();
	ofstream saveFile ("save/weightings.txt");
	saveFile << saveText; 
	
	saveFile.close();
}

void MEP_class::saveMEP()
{
	ostringstream sstream;
	string saveText = "";
	
	cout << "saving MEP" << endl;
	for (int j=0; j<200; j++)
	{	
		for (int i=0;i<15; i++)
		{
			sstream << MEP_class::mep[j][i] << ",";
		}
		sstream << endl;
	}
	saveText = sstream.str();
	ofstream saveFile ("save/mep.txt");
	saveFile << saveText; 
	
	saveFile.close();
}

void MEP_class::saveData(double data[])
{
	ostringstream sstream;
	string saveText = "";
		
	cout << "saving data" << endl;
	for (int i=0; i<400; i++)
	{	
			sstream << data[i] << ",";
	}

	sstream << endl;
	saveText = sstream.str();
	ofstream saveFile ("save/data_out.txt");
	saveFile << saveText; 
	
	saveFile.close();
}
