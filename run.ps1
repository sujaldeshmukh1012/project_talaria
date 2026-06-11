# Activate virtual environment
& ".\env\Scripts\Activate.ps1"

# Install dependencies
python -m pip install --upgrade pip
pip install -r requirements.txt

# Run AI Pilot
python main.py