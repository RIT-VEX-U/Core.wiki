## Vector2D
[Header](https://github.com/RIT-VEX-U/Core/blob/master/include/utils/vector.h) | [Source](https://github.com/RIT-VEX-U/Core/blob/master/src/utils/vector.cpp)

This is an object representation of a 2-dimensional vector. It offers easy vector math and transformation between cartesian and polar coordinates.

#### Object Creation
```C++
Vector my_vec_polar(deg2rad(90), 5); // (angle, mag) representation
// OR
point_t my_point = {.x=0, .y=5};
Vector my_vec_cart(my_point); // (x,y) representation
```

#### Usage

_<u>Conversions</u>_ (`get_x()`, `get_y()`, `get_dir()`, `get_mag()`, `point()`) - Allows the user to convert out to vector components in either cartesian coordinates or polar coordinates, or straight to a cartesian point.

_<u>Math Operations</u>_ (`+`, `-`, `*`, `normalize()`) - Vector objects can directly be added, subtracted or multiplied (by a scalar) as if the were primitive types. Normalize will turn the vector into a 'unit vector' by scaling the magnitude down to 1.0.

_<u>Extra Utilities</u>_ (`deg2rad()`, `rad2deg()`) - simple one-liner functions to convert degrees->radians or radians->degrees.

_<u>Method Headers</u>_
```C++
double get_dir();
double get_mag();
double get_x();
double get_y();
Vector::point_t point();
Vector normalize();
Vector operator*(const double &x);
Vector operator+(const Vector &other);
Vector operator-(const Vector &other);
```
_<u>Usage Example</u>_
```C++
Vector new_vec = my_vec_cart + my_vec_polar;
Vector scaled_vec = new_vec * 5;
Vector unit_vec = new_vec.normalize();
double x=scaled_vec.get_x(), y=scaled_vec.get_y();
point_t p = scaled_vec.point();
```
## PID

## FeedForward

## Motion Profiles

## Pure Pursuit

## Generic Auto

## Auto Chooser