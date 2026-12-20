"""Print calibrated vector tag36h11 sheets. Requires ReportLab and opencv-contrib on desktop only."""
from pathlib import Path

import cv2
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen.canvas import Canvas


def generate(path):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    pdf = Canvas(str(path), pagesize=letter, invariant=1)
    pdf.setTitle("Team 1086  |  Practice AprilTags 101 and 102")
    pdf.setAuthor("Team 1086")
    for tag in (101, 102):
        pdf.setFillColor(HexColor("#15323E"))
        pdf.setFont("Helvetica-Bold", 11)
        pdf.drawString(54, 742, "1086   /   HOME PRACTICE")
        pdf.drawRightString(558, 742, "tag36h11    /    ID " + str(tag))
        pdf.setFont("Helvetica-Bold", 16)
        pdf.drawCentredString(306, 699, "THIS EDGE UP")
        # The full 8 x 8 black boundary is 468 pt = 6.5 inches, with >1 module of white.
        cells = cv2.aruco.generateImageMarker(dictionary, tag, 8)
        pdf.setFillColorRGB(0, 0, 0)
        pdf.rect(72, 162, 468, 468, stroke=0, fill=1)
        pdf.setFillColorRGB(1, 1, 1)
        for y, row in enumerate(cells):
            for x, white in enumerate(row):
                if white:
                    pdf.rect(72+58.5*x, 630-58.5*(y+1), 58.5, 58.5, stroke=0, fill=1)
        pdf.setFillColor(HexColor("#15323E"))
        pdf.setFont("Helvetica-Bold", 12)
        pdf.drawCentredString(306, 80, "Print on US Letter at 100% or Actual Size. Turn off Fit to Page.")
        pdf.setFont("Helvetica", 11)
        pdf.drawCentredString(306, 59, "Check the black square measures 165.1 mm (6.50 in) on both sides.")
        pdf.drawCentredString(306, 42, "Keep the white border. Mount flat and measure to the center.")
        pdf.showPage()
    pdf.save()


if __name__ == "__main__":
    generate(Path(__file__).resolve().parents[1]/"output/pdf/practice-tags.pdf")
