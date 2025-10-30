import os
import pandas as pd
import matplotlib.pyplot as plt

# Step 1: Define path to 'datalogging' directory
def get_datalogging_path():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    data_dir = os.path.join(base_dir, 'datalogging')
    return data_dir

# Step 2: List all CSV files
def list_csv_files(directory):
    return [f for f in os.listdir(directory) if f.endswith('.csv')]

# Step 3: Let user select a CSV file
def choose_file(files):
    print("\nAvailable CSV files in 'datalogging':")
    for i, file in enumerate(files):
        print(f"{i + 1}. {file}")
    while True:
        try:
            choice = int(input("Enter the number of the file you want to load: "))
            if 1 <= choice <= len(files):
                return files[choice - 1]
            else:
                print("Invalid number. Try again.")
        except ValueError:
            print("Please enter a valid number.")

# Step 4: Plot data
def plot_data(df):
    # Parse datetime column
    df['datetime'] = pd.to_datetime(df['datetime'])

    # Plot acceleration
    plt.figure(figsize=(12, 8))

    plt.subplot(3, 1, 1)
    plt.plot(df['datetime'], df['x_accel'], label='X', alpha=0.7)
    plt.plot(df['datetime'], df['y_accel'], label='Y', alpha=0.7)
    plt.plot(df['datetime'], df['z_accel'], label='Z', alpha=0.7)
    plt.title('Acceleration Over Time')
    plt.ylabel('Acceleration (m/s²)')
    plt.legend()

    # Plot velocity
    plt.subplot(3, 1, 2)
    plt.plot(df['datetime'], df['velocity_kmh'], color='green')
    plt.title('Velocity Over Time')
    plt.ylabel('Velocity (km/h)')

    # Plot GPS path
    plt.subplot(3, 1, 3)
    plt.plot(df['longitude'], df['latitude'], marker='o', linestyle='-', color='blue')
    plt.title('GPS Path')
    plt.xlabel('Longitude')
    plt.ylabel('Latitude')

    plt.tight_layout()
    plt.show()

# Step 5: Main function
def main():
    data_dir = get_datalogging_path()
    
    if not os.path.exists(data_dir):
        print(f"Directory 'datalogging' not found at: {data_dir}")
        return

    csv_files = list_csv_files(data_dir)
    if not csv_files:
        print("No CSV files found in 'datalogging'.")
        return

    selected_file = choose_file(csv_files)
    file_path = os.path.join(data_dir, selected_file)

    try:
        df = pd.read_csv(file_path, names=[
            'datetime', 'x_accel', 'y_accel', 'z_accel',
            'latitude', 'longitude', 'velocity_kmh'
        ], header=0)  # Assumes first row is header
    except Exception as e:
        print(f"Error reading CSV file: {e}")
        return

    plot_data(df)

if __name__ == "__main__":
    main()
