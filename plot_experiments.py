import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.lines import Line2D

# --- Publication Aesthetics (ICML / IEEE Style) ---
plt.rcParams.update({
    'font.family': 'serif',
    'font.serif': ['Times New Roman', 'Times', 'DejaVu Serif'],
    'mathtext.fontset': 'stix', 
    'axes.labelsize': 14,
    'font.size': 12,
    'legend.fontsize': 10,
    'xtick.labelsize': 12,
    'ytick.labelsize': 12,
    'axes.linewidth': 1.2,
    'grid.alpha': 0.2,
    'grid.linestyle': '-'
})

# --- Configuration ---
robot_radius = 0.18
goal_x, goal_y = -0.451, -3.002
system_rate_hz = 100.0  # From C++ timer_period_ms = 10

# Define your experimental matrix filenames
trials = {
    'Baseline (No CBF)': 'sim_data_baseline.csv',
    'eps = 0.02': 'sim_data_eps_0.02.csv',
    'eps = 0.10': 'sim_data_eps_0.10.csv',
    'eps = 0.30': 'sim_data_eps_0.30.csv'
}

colors = {'Baseline (No CBF)': 'black', 'eps = 0.02': '#0072BD', 'eps = 0.10': '#D95319', 'eps = 0.30': '#77AC30'}
line_styles = {'Baseline (No CBF)': '--', 'eps = 0.02': '-', 'eps = 0.10': '-', 'eps = 0.30': '-'}

def process_and_export_data():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    data_dir = os.path.join(current_dir, 'data')
    tikz_dir = os.path.join(current_dir, 'tikz_exports')
    figures_dir = os.path.join(current_dir, 'figures')
    
    os.makedirs(tikz_dir, exist_ok=True)
    os.makedirs(figures_dir, exist_ok=True)

    compute_results = []
    loaded_data = {}
    obs_df = None

    # 1. Load Obstacles (Use the map from the 0.02 run as the unified obstacle map)
    obs_file = os.path.join(data_dir, 'sim_data_eps_0.02_obstacles.csv')
    if os.path.exists(obs_file):
        obs_df = pd.read_csv(obs_file)
        # Export a clean copy for TikZ
        obs_df.to_csv(os.path.join(tikz_dir, 'tikz_obstacles.csv'), index=False)
        print(f"Loaded and exported obstacle map.")

    # 2. Process Each Trial
    for label, filename in trials.items():
        filepath = os.path.join(data_dir, filename)
        if not os.path.exists(filepath):
            print(f"Skipping {label}: {filename} not found.")
            continue

        df = pd.read_csv(filepath)
        df['time'] = df['time'] - df['time'].iloc[0] # Normalize time

        # Calculate tracking error
        u_held = df[['u_x', 'u_y']].to_numpy()
        u_nom = df[['u_nom_x', 'u_nom_y']].to_numpy()
        df['tracking_error'] = np.linalg.norm(u_held - u_nom, axis=1)

        loaded_data[label] = df

        # --- Compute Savings Calculation ---
        total_time = df['time'].iloc[-1]
        actual_qp_solves = len(df[df['mode'] == 'CBF_ACTIVE'])
        theoretical_periodic_solves = int(total_time * system_rate_hz)
        
        savings = 0.0 if 'Baseline' in label else (1.0 - (actual_qp_solves / theoretical_periodic_solves)) * 100

        compute_results.append({
            'Trial': label,
            'Time_s': round(total_time, 2),
            'QP_Solves': actual_qp_solves,
            'Periodic_Solves': theoretical_periodic_solves,
            'Savings_Pct': round(savings, 2)
        })

        # --- TikZ Data Export (Downsampled to 20Hz to prevent LaTeX memory overload) ---
        tikz_df = df.iloc[::5].copy() 
        safe_name = label.replace(' ', '_').replace('=', '').replace('(', '').replace(')', '')
        
        # Export separate clean CSVs for TikZ to easily read via \addplot table
        tikz_df[['time', 'x', 'y', 'mode']].to_csv(os.path.join(tikz_dir, f'tikz_traj_{safe_name}.csv'), index=False)
        tikz_df[['time', 'min_h', 'mode']].to_csv(os.path.join(tikz_dir, f'tikz_safety_{safe_name}.csv'), index=False)
        tikz_df[['time', 'tracking_error']].to_csv(os.path.join(tikz_dir, f'tikz_error_{safe_name}.csv'), index=False)
        tikz_df[['time', 'max_r']].to_csv(os.path.join(tikz_dir, f'tikz_trigger_{safe_name}.csv'), index=False)

    # 3. Export Compute Savings Table
    if compute_results:
        compute_df = pd.DataFrame(compute_results)
        compute_df.to_csv(os.path.join(tikz_dir, 'tikz_compute_savings.csv'), index=False)
        print("\n--- Computational Results (Exported for Table) ---")
        print(compute_df.to_string(index=False))

    return loaded_data, obs_df, figures_dir

def generate_overlaid_plots(loaded_data, obs_df, figures_dir):
    print("\nGenerating Overlaid Verification Plots...")
    
    # --- Trajectory Overlay ---
    fig_traj, ax_traj = plt.subplots(figsize=(7, 6))
    if obs_df is not None:
        for _, obs in obs_df.iterrows():
            ox, oy, orad = obs['x'], obs['y'], obs['radius']
            safe_radius = orad + robot_radius + 0.05 
            ax_traj.add_patch(patches.Circle((ox, oy), orad, facecolor='black', alpha=0.3, zorder=1))
            ax_traj.add_patch(patches.Circle((ox, oy), safe_radius, edgecolor='black', facecolor='none', linewidth=1.0, linestyle='--', zorder=2))

    for label, df in loaded_data.items():
        ax_traj.plot(df['x'], df['y'], color=colors[label], linestyle=line_styles[label], linewidth=2.0, label=label, zorder=3)
        cbf_df = df[df['mode'] == 'CBF_ACTIVE']
        if not cbf_df.empty:
            ax_traj.scatter(cbf_df['x'], cbf_df['y'], color=colors[label], s=15, zorder=4, alpha=0.5)

    if loaded_data:
        first_df = list(loaded_data.values())[0]
        ax_traj.plot(first_df.iloc[0]['x'], first_df.iloc[0]['y'], marker='o', markersize=8, markeredgecolor='black', markerfacecolor='#77AC30', linestyle='None', zorder=5)
    ax_traj.plot(goal_x, goal_y, marker='x', markersize=10, markeredgecolor='black', markeredgewidth=2.0, linestyle='None', zorder=5)

    ax_traj.set_aspect('equal')
    ax_traj.set_xlabel('x (m)')
    ax_traj.set_ylabel('y (m)')
    ax_traj.grid(True)
    ax_traj.legend(loc='center left', bbox_to_anchor=(1.05, 0.5), frameon=False)
    fig_traj.savefig(os.path.join(figures_dir, 'overlay_trajectory.pdf'), format='pdf', bbox_inches='tight')
    plt.close(fig_traj)

    # --- Safety Overlay ---
    fig_safe, ax_safe = plt.subplots(figsize=(8, 4))
    ax_safe.axhline(0, color='red', linestyle='-', linewidth=1.5, label='Collision Boundary (h=0)')
    for label, df in loaded_data.items():
        ax_safe.plot(df['time'], df['min_h'], color=colors[label], linestyle=line_styles[label], linewidth=2.0, label=label)
    
    ax_safe.set_xlabel('Time t (s)')
    ax_safe.set_ylabel('Barrier Function Value min h(x)')
    ax_safe.grid(True)
    ax_safe.legend(loc='center left', bbox_to_anchor=(1.05, 0.5), frameon=False)
    fig_safe.savefig(os.path.join(figures_dir, 'overlay_safety.pdf'), format='pdf', bbox_inches='tight')
    plt.close(fig_safe)

    # --- Error Overlay ---
    fig_err, ax_err = plt.subplots(figsize=(8, 4))
    for label, df in loaded_data.items():
        if 'Baseline' not in label: # Baseline doesn't have meaningful tracking error logic vs a CBF
            ax_err.plot(df['time'], df['tracking_error'], color=colors[label], linestyle=line_styles[label], linewidth=2.0, label=label)
    
    ax_err.set_xlabel('Time t (s)')
    ax_err.set_ylabel('Tracking Error ||u - u_nom||')
    ax_err.grid(True)
    ax_err.legend(loc='center left', bbox_to_anchor=(1.05, 0.5), frameon=False)
    fig_err.savefig(os.path.join(figures_dir, 'overlay_error.pdf'), format='pdf', bbox_inches='tight')
    plt.close(fig_err)

    # --- Trigger Overlay ---
    fig_trig, ax_trig = plt.subplots(figsize=(8, 4))
    ax_trig.axhline(0, color='red', linestyle='--', linewidth=2.0, label='Activation Threshold (r = 0)')
    for label, df in loaded_data.items():
        if 'Baseline' not in label:
            ax_trig.plot(df['time'], df['max_r'], color=colors[label], linestyle=line_styles[label], linewidth=2.0, label=label)
    
    ax_trig.set_xlabel('Time t (s)')
    ax_trig.set_ylabel('Trigger Function max(r)')
    ax_trig.grid(True)
    ax_trig.legend(loc='center left', bbox_to_anchor=(1.05, 0.5), frameon=False)
    fig_trig.savefig(os.path.join(figures_dir, 'overlay_trigger.pdf'), format='pdf', bbox_inches='tight')
    plt.close(fig_trig)

if __name__ == '__main__':
    data, obstacles, figs_dir = process_and_export_data()
    if data:
        generate_overlaid_plots(data, obstacles, figs_dir)
        print("Done. Check the 'tikz_exports' and 'figures' directories.")