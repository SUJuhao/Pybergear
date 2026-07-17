import json
import os
import numpy as np


class ConfigLoader:
    """Utility class for loading configuration parameters from config.json"""
    
    def __init__(self, config_file="config.json"):
        """
        Initialize the config loader.
        
        Args:
            config_file (str): Path to the configuration file relative to the root directory
        """
        # Find the root directory (where config.json is located)
        current_dir = os.path.dirname(os.path.abspath(__file__))
        self.config_path = os.path.join(current_dir, config_file)
        
        # Load the configuration
        self._load_config()
    
    def _load_config(self):
        """Load the configuration from the JSON file."""
        try:
            with open(self.config_path, 'r') as f:
                self.config = json.load(f)
        except FileNotFoundError:
            raise FileNotFoundError(f"Configuration file not found: {self.config_path}")
        except json.JSONDecodeError:
            raise ValueError(f"Invalid JSON in configuration file: {self.config_path}")
    
    def get_trajectory_scale_factor(self):
        """Get the trajectory scale factor."""
        return float(self.config["trajectory"]["scale_factor"])
    
    def get_joint_start(self):
        """Get the joint start configuration as numpy array."""
        return np.array(self.config["joint_euclidean"]["joint_start"])
    
    def get_gear_ratio(self):
        """Get the gear ratio as numpy array."""
        return np.array(self.config["joint_euclidean"]["gear_ratio"])
    
    def get_config_section(self, section):
        """
        Get a specific section of the configuration.
        
        Args:
            section (str): The section name
            
        Returns:
            dict: The configuration section
        """
        return self.config.get(section, {})


# Global instance for easy access
_config_loader = None

def get_config():
    """Get the global configuration loader instance."""
    global _config_loader
    if _config_loader is None:
        _config_loader = ConfigLoader()
    return _config_loader


def load_config(config_file="config.json"):
    """Load the complete configuration dictionary."""
    return ConfigLoader(config_file).config
