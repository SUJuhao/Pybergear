import os
import subprocess
import logging
import sys
import json

def run_command(command, cwd=None):
    """Run a command and return its output"""
    try:
        result = subprocess.run(
            command,
            cwd=cwd,
            shell=True,
            check=True,
            text=True,
            capture_output=True
        )
        logging.info(f"Successfully ran: {command}")
        return result.stdout
    except subprocess.CalledProcessError as e:
        logging.error(f"Error running command '{command}': {e}")
        logging.error(f"Command output: {e.output}")
        sys.exit(1)

def read_config():
    """Read and return configuration from config.json"""
    try:
        with open('config.json', 'r') as f:
            config = json.load(f)
        return config
    except Exception as e:
        logging.error(f"Error reading config.json: {e}")
        sys.exit(1)

def main():
    # Set up logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s'
    )
    
    # Read and display configuration
    config = read_config()
    gear_ratios = config['joint_euclidean']['gear_ratio']
    scale_factor = config['trajectory']['scale_factor']
    
    logging.info("="*60)
    logging.info("Current Configuration:")
    logging.info(f"Gear Ratios: [Rotation: {gear_ratios[0]}, Trolley: {gear_ratios[1]}, Lift: {gear_ratios[2]}]")
    logging.info(f"Trajectory Scale Factor: {scale_factor}")
    logging.info("="*60)
    
    # Store the root directory
    root_dir = os.getcwd()
    traj_dir = os.path.join(root_dir, 'Traj')
    
    logging.info("Starting trajectory generation process...")
    
    # Change to Traj directory
    os.chdir(traj_dir)
    logging.info(f"Changed to directory: {traj_dir}")
    
    # Run trajectory generation scripts in sequence
    scripts = [
        "python joint_euclidean.py",
        "python traj_scripts.py",
        "python traj_visor.py"
    ]
    
    for script in scripts:
        logging.info(f"Running {script}...")
        run_command(script, cwd=traj_dir)
    
    # Return to root directory
    os.chdir(root_dir)
    logging.info(f"Returned to root directory: {root_dir}")
    logging.info("Trajectory generation completed successfully!")

    # # Run the main Demo.py script
    logging.info("Running main Demo.py script...")
    run_command("python Demo.py", cwd=root_dir)
    logging.info("Demo completed successfully!")

if __name__ == "__main__":
    main() 