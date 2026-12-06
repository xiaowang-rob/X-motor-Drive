
import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# 1. 4219 12N14P motor parameters
# ==========================================

POLE_PAIRS = 7
SLOTS = 12
POLES = 14

COGGING_ORDER = np.lcm(SLOTS, POLES)  # 84

R = 0.45
L = 0.3e-3
PSI_F = 0.008

J = 2e-5
B = 2e-5

# Illustrative cogging torque parameters
T_COG_PK = 0.015
COG_PHASE = 0.0

# Open-loop voltage vector
U = 2.0
F_SCAN = 1.0

# Simulation
DT = 2e-6
T_END = 2.0

t = np.arange(0, T_END, DT)
theta_cmd = 2 * np.pi * F_SCAN * t


# ==========================================
# 2. Cogging torque model
# ==========================================

def cogging_torque(theta_m):

    return (
        T_COG_PK
        * np.sin(COGGING_ORDER * theta_m + COG_PHASE)
    )


# ==========================================
# 3. Electromagnetic simulation
# ==========================================

def simulate(U, T_COG_PK):

    global R

    theta_m = np.zeros(len(t))
    omega_m = np.zeros(len(t))

    ia = np.zeros(len(t))
    ib = np.zeros(len(t))

    tcog = np.zeros(len(t))
    telec = np.zeros(len(t))

    for k in range(1, len(t)):

        theta_e = POLE_PAIRS * theta_m[k-1]
        omega_e = POLE_PAIRS * omega_m[k-1]

        # Rotating alpha-beta voltage
        ua = U * np.cos(theta_cmd[k-1])
        ub = U * np.sin(theta_cmd[k-1])

        # Actual rotor back EMF
        ea = -PSI_F * omega_e * np.sin(theta_e)
        eb =  PSI_F * omega_e * np.cos(theta_e)

        # Stator current dynamics
        dia = (ua - R * ia[k-1] - ea) / L
        dib = (ub - R * ib[k-1] - eb) / L

        ia[k] = ia[k-1] + dia * DT
        ib[k] = ib[k-1] + dib * DT

        # Transform current into actual rotor dq frame
        c = np.cos(theta_e)
        s = np.sin(theta_e)

        iq = -ia[k] * s + ib[k] * c

        # PMSM electromagnetic torque
        telec[k] = 1.5 * POLE_PAIRS * PSI_F * iq

        # Cogging torque
        tcog[k] = (
            T_COG_PK
            * np.sin(COGGING_ORDER * theta_m[k-1]
                     + COG_PHASE)
        )

        # Mechanical dynamics
        domega = (
            telec[k]
            - tcog[k]
            - B * omega_m[k-1]
        ) / J

        omega_m[k] = omega_m[k-1] + domega * DT

        theta_m[k] = theta_m[k-1] + omega_m[k] * DT

    theta_e_actual = POLE_PAIRS * theta_m

    # Commanded dq current
    c = np.cos(theta_cmd)
    s = np.sin(theta_cmd)

    id_cmd = ia * c + ib * s
    iq_cmd = -ia * s + ib * c

    current_mag = np.sqrt(ia**2 + ib**2)

    return {
        "theta_m": theta_m,
        "theta_e": theta_e_actual,
        "omega_m": omega_m,
        "ia": ia,
        "ib": ib,
        "id": id_cmd,
        "iq": iq_cmd,
        "imag": current_mag,
        "tcog": tcog,
        "telec": telec,
    }


# ==========================================
# 4. Three excitation strengths
# ==========================================

cases = [
    ("Low voltage", 0.8, 0.015),
    ("Medium voltage", 2.0, 0.015),
    ("High voltage", 4.0, 0.015),
]

fig, axes = plt.subplots(
    4, 3, figsize=(16, 12), sharex=True
)

fig.suptitle(
    "4219 12N14P - Cogging Torque Simulation",
    fontsize=16
)

for col, (name, voltage, cogging) in enumerate(cases):

    result = simulate(voltage, cogging)

    # Rotor angle
    axes[0, col].plot(
        t, np.unwrap(theta_cmd),
        label="Command"
    )
    axes[0, col].plot(
        t, np.unwrap(result["theta_e"]),
        label="Actual rotor"
    )
    axes[0, col].set_title(name)
    axes[0, col].set_ylabel("Electrical angle (rad)")
    axes[0, col].grid()
    if col == 0:
        axes[0, col].legend()

    # Rotor speed
    axes[1, col].plot(
        t, result["omega_m"] * 60 / (2*np.pi)
    )
    axes[1, col].set_ylabel("RPM")
    axes[1, col].grid()

    # Current
    axes[2, col].plot(t, result["id"], label="Id_cmd")
    axes[2, col].plot(t, result["iq"], label="Iq_cmd")
    axes[2, col].set_ylabel("Current (A)")
    axes[2, col].grid()
    if col == 0:
        axes[2, col].legend()

    # Torque
    axes[3, col].plot(
        t, result["tcog"], label="Cogging torque"
    )
    axes[3, col].plot(
        t, result["telec"], label="Electromagnetic torque"
    )
    axes[3, col].set_ylabel("Torque (Nm)")
    axes[3, col].set_xlabel("Time (s)")
    axes[3, col].grid()
    if col == 0:
        axes[3, col].legend()

plt.tight_layout()
plt.show()


# ==========================================
# 5. Cogging torque spatial waveform
# ==========================================

theta = np.linspace(0, np.pi, 5000)

torque = T_COG_PK * np.sin(
    COGGING_ORDER * theta + COG_PHASE
)

plt.figure(figsize=(13, 4))
plt.plot(np.rad2deg(theta), torque)

plt.xlabel("Mechanical angle (degree)")
plt.ylabel("Cogging torque (Nm)")
plt.title("4219 12N14P Cogging Torque - 84 periods")
plt.grid()
plt.show()
