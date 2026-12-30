# Solar PV Maximum Power Point Tracking (MPPT) Using MATLAB & Simulink

## Project Overview
This project focuses on the design and simulation of a Solar Photovoltaic (PV) system using
the **Perturb and Observe (P&O) Maximum Power Point Tracking (MPPT) algorithm** in MATLAB/Simulink.
The system is designed to extract maximum available power from a solar PV panel under varying operating conditions.
An averaged Boost Converter is integrated with the MPPT controller to regulate the output voltage and improve power extraction efficiency.

## Objectives
- Develop a Solar PV system model using MATLAB/Simulink.
- Implement the Perturb and Observe (P&O) MPPT algorithm.
- Track the maximum power point of the solar PV panel.
- Integrate an averaged Boost Converter for voltage regulation.
- Analyze the voltage, current, and power characteristics of the PV system.
- Compare MPPT performance with a fixed-duty-cycle operating condition.

## Tools & Technologies
- MATLAB
- Simulink
- Power Electronics
- Solar Photovoltaic Systems
- MPPT Control Techniques

## System Specifications
- Energy Source      : Solar PV
- MPPT Technique     : Perturb and Observe (P&O)
- Converter          : Boost Converter
- Converter Model    : Averaged Model
- PWM Frequency      : 1 kHz
- Simulation Platform: MATLAB/Simulink

## Simulation Results

1. Simulink Circuit Diagram

![Simulation Circuit Diagram](./simulation_sircuit_diagram.png)

2. I-V and P-V Characteristic Curves

![I-V and P-V Characteristic Curves](./results/I-V_and_P-V_Characteristic_Curves.png)

3. MPPT Tracking Response

![MPPT Tracking Response](./results/MPPT_Tracking_Response.png)

4. PV Voltage and Current

![PV Voltage and Current](./results/PV_Voltage_and_Current.png)

5. Duty Cycle and PWM Response

![Duty Cycle and PWM Response](./results/Duty_Cycle_and_PWM_Response.png)

6. With MPPT vs Without MPPT

![With MPPT vs Without MPPT](./results/With_Vs_Without_MPPT.png)

## Working Principle
The system operates based on the following steps:

1. Solar PV Generation   : The PV panel converts solar energy into electrical energy.
2. Parameter Measurement : PV voltage and current are measured to calculate the generated power.
3. MPPT Algorithm        : The P&O algorithm periodically perturbs the operating voltage and observes the corresponding change in power.
4. Duty Cycle Adjustment : Based on the change in power, the controller adjusts the converter duty cycle to move towards the Maximum Power Point (MPP).
5. Boost Converter       : The averaged Boost Converter regulates the power transfer to the output.
6. Performance Analysis  : The system response is evaluated using voltage, current, and power characteristics.

## Key Observations
The project includes:

- Solar PV I-V characteristics.
- Solar PV P-V characteristics.
- Maximum Power Point tracking response.
- Boost Converter output response.
- Performance comparison between P&O MPPT and fixed-duty-cycle operation.

## Repository Structure

solar-pv-mppt-simulink/
│
├── results/
│   └── Simulation output files
│
├── build_solar_mppt_model.m
│
├── simulation_sircuit_diagram.png
│
├── solar_mppt_po.slx
│
└── README.md


## How to Run the Project

1. Clone or download this repository.
2. Open MATLAB.
3. Navigate to the downloaded project folder.
4. Open "solar_mppt_po.slx" in Simulink.
5. Run the simulation to observe the MPPT system response.

Alternatively, execute the MATLAB script:

build_solar_mppt_model

## Applications

- Solar photovoltaic power generation systems.
- Renewable energy conversion.
- Solar-powered battery charging systems.
- Grid-connected and standalone PV applications.
- Efficient solar energy utilization.

## Future Improvements

- Implement advanced MPPT techniques such as Incremental Conductance.
- Analyze system performance under varying solar irradiance and temperature.
- Integrate a battery energy storage system.
- Explore real-time hardware implementation.

## Conclusion

This project demonstrates the implementation of a Perturb and Observe-based MPPT controller for a Solar PV system using MATLAB/Simulink.
By integrating an averaged Boost Converter, the system aims to maximize solar energy extraction and provides a simulation-based platform 
for understanding renewable energy conversion and power electronics control.

Technologies: MATLAB | Simulink | Solar PV | MPPT | P&O Algorithm | Boost Converter

Project Type: Renewable Energy & Power Electronics Simulation
