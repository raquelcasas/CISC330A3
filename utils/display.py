"""Shared figure styling and coordinate formatting."""

INK, TEAL, ORANGE = "#203747", "#007367", "#ae421a"

def xyz(point):
    return "(" + ", ".join(f"{v:.2f}" for v in point) + ")"