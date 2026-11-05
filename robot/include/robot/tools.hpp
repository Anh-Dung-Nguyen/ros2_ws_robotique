#ifndef TOOLS_HPP
#define TOOLS_HPP
//Convert RGB color space to HSV color space
//R,G,B in [0,1]
//S,V in [0,1]
//H in [0,360[
void rgb2hsv(float r, float g, float b, float &h, float &s, float &v);

#endif