#include "robot/tools.hpp"
#include "cmath"
#define min_f(a, b, c)  (fminf(a, fminf(b, c)))
#define max_f(a, b, c)  (fmaxf(a, fmaxf(b, c)))


//Conversion rgb en hsv
void rgb2hsv(float r, float g, float b, float &h, float &s, float &v){
    float max = max_f(r, g, b);
    float min = min_f(r, g, b);
    v = (max + min) / 2.0;
    if (max == 0.0f) {
        s = 0;
        h = 0;
    }
    else if (max - min == 0.0f) {
        s = 0;
        h = 0;
    }
    else {
        s = (max - min) / max;
        if (max == r) {
            h = 60 * ((g - b) / (max - min)) + 0;
        }
        else if (max == g) {
            h = 60 * ((b - r) / (max - min)) + 120;
        }
        else {
            h = 60 * ((r - g) / (max - min)) + 240;
        }
    }
    if (h < 0) h += 360.0f;
}