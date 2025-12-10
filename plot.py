import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

# --- 1. Load and Preprocess Data ---
file_path = 'result.csv'

if not os.path.exists(file_path):
    print(f"Error: {file_path} not found.")
    exit()

df = pd.read_csv(file_path)

# Filter out failed attempts (optional, but usually we analyze successful motion)
# Uncomment the next line if you want to exclude rows where failed_attempts > 0
# df = df[df['failed_attempts'] == 0]

# Identify Trials: A new trial starts when phase is 'start_state'
df['trial_id'] = (df['phase'] == 'start_state').cumsum()

# Joint columns as per your C++ code
joint_cols = ['arm_elbow_joint', 'arm_shoulder_lift_joint', 'arm_shoulder_pan_joint', 
              'arm_wrist_1_joint', 'arm_wrist_2_joint', 'arm_wrist_3_joint']

# Clean joint names for display
clean_names = [c.replace('arm_', '').replace('_joint', '') for c in joint_cols]

# --- 2. Aggregate Data per Trial ---
# Since movement accumulates, the value in the LAST phase of the trial represents the total.
trial_data = df.groupby('trial_id').last()

# Calculate specific metrics
trial_movement_per_joint = trial_data[joint_cols]
trial_total_movement = trial_movement_per_joint.sum(axis=1)
trial_total_time = df.groupby('trial_id')['planning_time_seconds'].sum()

# --- 3. Generate Graphs ---
# We will create a multi-panel figure to show all requested data
fig = plt.figure(figsize=(16, 12))
plt.subplots_adjust(hspace=0.4, wspace=0.3)

# --- Graph 1: Per-Joint Movement Statistics (Box Plot) ---
ax1 = fig.add_subplot(2, 2, 1)
# Create boxplot
box = ax1.boxplot(trial_movement_per_joint.values, patch_artist=True, labels=clean_names)
# Style
for patch in box['boxes']:
    patch.set_facecolor('skyblue')
ax1.set_title('1. Per-Joint Movement Statistics\n(Distribution across all trials)', fontsize=12, fontweight='bold')
ax1.set_ylabel('Total Angular Movement (Radians)')
ax1.grid(axis='y', linestyle='--', alpha=0.6)
ax1.tick_params(axis='x', rotation=30)

# --- Graph 2: Total Movement per Trial (Bar Chart) ---
ax2 = fig.add_subplot(2, 2, 2)
bars = ax2.bar(trial_total_movement.index.astype(str), trial_total_movement.values, color='salmon', edgecolor='black')
ax2.set_title('2. Total Movement per Trial', fontsize=12, fontweight='bold')
ax2.set_xlabel('Trial ID')
ax2.set_ylabel('Sum of All Joints (Radians)')
ax2.grid(axis='y', linestyle='--', alpha=0.6)

# --- Graph 3: Baseline vs. Constrained (Visual Comparison) ---
# We plot Total Time and Total Movement side-by-side per trial to see the shift
ax3 = fig.add_subplot(2, 2, 3)
x = np.arange(len(trial_total_time))
width = 0.35

rects1 = ax3.bar(x - width/2, trial_total_time.values, width, label='Total Planning Time (s)', color='lightgreen', edgecolor='black')
# Create a twin axis for movement to plot them on the same chart
ax3b = ax3.twinx()
rects2 = ax3b.bar(x + width/2, trial_total_movement.values, width, label='Total Movement (rad)', color='orange', edgecolor='black', alpha=0.7)

ax3.set_title('3. Comparison: Baseline vs Constrained\n(Time vs. Movement per Trial)', fontsize=12, fontweight='bold')
ax3.set_xlabel('Trial ID')
ax3.set_ylabel('Time (s)')
ax3b.set_ylabel('Movement (rad)')
ax3.set_xticks(x)
ax3.set_xticklabels(trial_total_time.index)
# Combined legend
lines_1, labels_1 = ax3.get_legend_handles_labels()
lines_2, labels_2 = ax3b.get_legend_handles_labels()
ax3.legend(lines_1 + lines_2, labels_1 + labels_2, loc='upper left')

# --- Graph 4: Plan Times (Stats) ---
ax4 = fig.add_subplot(2, 2, 4)
# We analyze the raw planning times for every single step
plan_times = df['planning_time_seconds']
parts = ax4.violinplot(plan_times, showmeans=False, showmedians=True)
for pc in parts['bodies']:
    pc.set_facecolor('#D43F3A')
    pc.set_edgecolor('black')
    pc.set_alpha(0.7)

ax4.set_title('4. Planning Time Distribution\n(Min, Q1, Median, Q3, Max)', fontsize=12, fontweight='bold')
ax4.set_ylabel('Planning Time (seconds)')
ax4.set_xticks([1])
ax4.set_xticklabels(['All Phases'])
ax4.grid(axis='y', linestyle='--', alpha=0.6)

# Add text box with exact stats
stats = plan_times.describe()
stats_text = (f"Count: {stats['count']:.0f}\n"
              f"Min: {stats['min']:.2f}s\n"
              f"Q1: {stats['25%']:.2f}s\n"
              f"Median: {stats['50%']:.2f}s\n"
              f"Q3: {stats['75%']:.2f}s\n"
              f"Max: {stats['max']:.2f}s")
ax4.text(0.95, 0.95, stats_text, transform=ax4.transAxes, 
         verticalalignment='top', horizontalalignment='right', 
         bbox=dict(boxstyle='round', facecolor='white', alpha=0.9))

# Save and Show
plt.tight_layout()
output_file = 'robotics_analysis_report.png'
plt.savefig(output_file)
print(f"Analysis complete. Graph saved to {output_file}")
plt.show()

# --- Print Text Summary ---
print("\n--- Statistical Summary ---")
print("Mean Movement per Joint (Radians per Trial):")
print(trial_movement_per_joint.mean().to_string())
print("\nPlan Time Statistics:")
print(stats[['min', '25%', '50%', '75%', 'max']].to_string())