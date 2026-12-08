from utils.config import (ABLATION_DIAMETER_MM, LESION_DIAMETER_MM)

def maximum_targeting_error():
    """Calculate the maximum permissible targeting error that
    still allows complete ablation of a lesion.
    
    Both the ablation volume and the lesion are assumed to be
    spherical, with the intended target located at the centre
    of the lesion.
    
    For complete lesion coverage:
    
        TRE + lesion_radius <= ablation_radius
        
    Therefore:
        
        maxTRE = ablation_radius - lesion_radius
        
    Returns:
        Maximum allowable targeting error (mm)."""

    ablation_radius = ABLATION_DIAMETER_MM / 2
    lesion_radius = LESION_DIAMETER_MM / 2

    max_TRE = ablation_radius - lesion_radius

    return max_TRE

if __name__ == "__main__":

    print(f"Ablation diameter: {ABLATION_DIAMETER_MM:.2f} mm")
    print(f"Lesion diameter: {LESION_DIAMETER_MM:.2f} mm")

    max_TRE = maximum_targeting_error()

    print(f"Maximum targeting error: {max_TRE:.2f} mm")