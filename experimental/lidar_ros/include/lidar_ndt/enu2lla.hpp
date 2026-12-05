#ifndef ENU2LLA_HPP_
#define ENU2LLA_HPP_


#include <chrono> // for seconds()
#include <thread> // for sleep_for()
#include <cmath>
#include <iostream>

using std::this_thread::sleep_for;
using std::chrono::milliseconds;


// enu to wgs84 latitude longitude altitude
namespace enu2lla
{
#define FE_WGS84        (1.0/298.257223563) // earth flattening (WGS84)
#define RE_WGS84        6378137.0           // earth semimajor axis (WGS84) (m)

inline void llhToXyz(double lat, double lon, double height, double &x, double &y, double &z)
{
    double sinp = sin(lat * M_PI / 180.0);
    double cosp = cos(lat * M_PI / 180.0);
    double sinl = sin(lon * M_PI / 180.0);
    double cosl = cos(lon * M_PI / 180.0);
    double e2 = FE_WGS84 * (2.0 - FE_WGS84);
    double v = RE_WGS84 / sqrt(1.0 - e2 * sinp * sinp);

    x = (v + height) * cosp * cosl;
    y = (v + height) * cosp * sinl;
    z = (v * (1.0 - e2) + height) * sinp;
}

inline void xyzToLlh(double x, double y, double z, double &lat, double &lon, double &height)
{
    double e2 = FE_WGS84 * (2.0 - FE_WGS84);
    double r2 = x * x + y * y;
    double za = z;
    double zk = 0.0;
    double sinp = 0.0;
    double v = RE_WGS84;

    while (fabs(za - zk) >= 1E-6) {
        zk = za;
        sinp = za / sqrt(r2 + za * za);
        v = RE_WGS84 / sqrt(1.0 - e2 * sinp * sinp);
        za = z + v * e2 * sinp;
    }

    lat = (r2 > 1E-12 ? atan(za / sqrt(r2)) : (z > 0.0 ? M_PI / 2.0 : -M_PI / 2.0)) * 180.0 / M_PI;
    lon = (r2 > 1E-12 ? atan2(y, x) : 0.0) * 180.0 / M_PI;
    height = sqrt(r2 + za * za) - v;
}

inline void createEnuMatrix(double lat, double lon, double *enuMat)
{
    double so = sin(lon * M_PI / 180.0);
    double co = cos(lon * M_PI / 180.0);
    double sa = sin(lat * M_PI / 180.0);
    double ca = cos(lat * M_PI / 180.0);

    // ENU
    enuMat[0] = -so;
    enuMat[1] = co;
    enuMat[2] = 0.0;

    enuMat[3] = -sa * co;
    enuMat[4] = -sa * so;
    enuMat[5] = ca;

    enuMat[6] = ca * co;
    enuMat[7] = ca * so;
    enuMat[8] = sa;
}

inline void enuToLlh(const double *iLlh, const double *xyz, double *llh)
{
    double ix, iy, iz;
    llhToXyz(iLlh[0], iLlh[1], iLlh[2], ix, iy, iz);

    double enuMat[9];
    createEnuMatrix(iLlh[0], iLlh[1], enuMat);

    double x = enuMat[0] * xyz[0] + enuMat[3] * xyz[1] + enuMat[6] * xyz[2] + ix;
    double y = enuMat[1] * xyz[0] + enuMat[4] * xyz[1] + enuMat[7] * xyz[2] + iy;
    double z = enuMat[2] * xyz[0] + enuMat[5] * xyz[1] + enuMat[8] * xyz[2] + iz;

    xyzToLlh(x, y, z, llh[0], llh[1], llh[2]);
}
}


namespace WgsConversions
{
    inline void rot(double R[3][3], const double angle, const int axis) {
        double cang = cos(angle * M_PI / 180);
        double sang = sin(angle * M_PI / 180);

        if (axis == 1)
        {
            R[0][0] = 1;
            R[0][1] = 0;
            R[0][2] = 0;
            R[1][0] = 0;
            R[2][0] = 0;
            R[1][1] = cang;
            R[2][2] = cang;
            R[1][2] = sang;
            R[2][1] = -sang;
        }
        else if (axis == 2)
        {
            R[0][1] = 0;
            R[1][0] = 0;
            R[1][1] = 1;
            R[1][2] = 0;
            R[2][1] = 0;
            R[0][0] = cang;
            R[2][2] = cang;
            R[0][2] = -sang;
            R[2][0] = sang;
        }
        else if (axis == 3)
        {
            R[2][0] = 0;
            R[2][1] = 0;
            R[2][2] = 1;
            R[0][2] = 0;
            R[1][2] = 0;
            R[0][0] = cang;
            R[1][1] = cang;
            R[1][0] = -sang;
            R[0][1] = sang;
        }
    }
    inline void matrixMultiply(double c[3], const double A[3][3], const double b[3]){

        c[0] = A[0][0] * b[0] + A[0][1] * b[1] + A[0][2] * b[2];
        c[1] = A[1][0] * b[0] + A[1][1] * b[1] + A[1][2] * b[2];
        c[2] = A[2][0] * b[0] + A[2][1] * b[1] + A[2][2] * b[2];

    }

    //------------------------------------------------------------------------------------------------
    // WgsConversions::matrixMultiply [Private]  --- Multiply 3x3 matrix times another 3x3 matrix C=AB
    //------------------------------------------------------------------------------------------------
    inline void matrixMultiply(double C[3][3], const double A[3][3], const double B[3][3]){

        C[0][0] = A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0];
        C[0][1] = A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1];
        C[0][2] = A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2];
        C[1][0] = A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0];
        C[1][1] = A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1];
        C[1][2] = A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2];
        C[2][0] = A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0];
        C[2][1] = A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1];
        C[2][2] = A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2];

    }

    inline void rot3d(double R[3][3], const double reflat, const double reflon)
    {

        double R1[3][3],R2[3][3];

        rot(R1, 90 + reflon, 3);
        rot(R2, 90 - reflat, 1);

        matrixMultiply(R, R2, R1);
    }



    inline bool lla2xyz(double xyz[3], const double lla[3]){

        if ((lla[0] < -90.0) | (lla[0] > +90.0) | (lla[1] < -180.0) | (lla[1] > +360.0)){
            std::cout << "WGS lat or WGS lon out of range" << std::endl;
            return 0;
        }

        double A_EARTH = 6378137.0;
        double flattening = 1.0/298.257223563;
        double NAV_E2 = (2.0-flattening)*flattening; // also e^2
        double deg2rad = M_PI/180.0;

        double slat = sin(lla[0]*deg2rad);
        double clat = cos(lla[0]*deg2rad);
        double r_n = A_EARTH/sqrt(1.0 - NAV_E2*slat*slat);
        xyz[0] = (r_n + lla[2])*clat*cos(lla[1]*deg2rad);
        xyz[1] = (r_n + lla[2])*clat*sin(lla[1]*deg2rad);
        xyz[2] = (r_n*(1.0 - NAV_E2) + lla[2])*slat;

        return 1;
    }
    inline bool xyz2enu(double enu[3], const double xyz[3], const double ref_lla[3]){

        double ref_xyz[3],diff_xyz[3],R[3][3];

        // First, calculate the xyz of reflat, reflon, refalt
        if (!lla2xyz(ref_xyz,ref_lla))
            return 0;

        //Difference xyz from reference point
        diff_xyz[0] = xyz[0] - ref_xyz[0];
        diff_xyz[1] = xyz[1] - ref_xyz[1];
        diff_xyz[2] = xyz[2] - ref_xyz[2];

        rot3d(R, ref_lla[0], ref_lla[1]);

        matrixMultiply(enu,R,diff_xyz);

        return 1;
    }


    //------------------------------------------------------------------------------------------------
    // WgsConversions::lla2enu [Public]  --- convert from (Lat,Long,Alt) to (East,North,Up)
    //------------------------------------------------------------------------------------------------
    inline bool lla2enu(double enu[3], const double lla[3], const double ref_lla[3]){

        double xyz[3];

        if(!lla2xyz(xyz,lla))
            return 0;

        if(!xyz2enu(enu,xyz,ref_lla))
            return 0;

    return 1;
    }
}

#endif // ENU2LLA_HPP_
