import math

# Units are in mm and radians!!

f = 54.85  # Base radius
e = 12.5   # End effector radius
rf = 100.0 # Bicep length
re = 200.0 # Forearm length

R = (f - e) / (2 * math.sqrt(3)) * 2

def _calc_angle(x0, y0, z0):
    y1 = -R 
    y0 -= y1 
    
    a = 2 * rf * y0
    b = 2 * rf * z0
    c = x0**2 + y0**2 + z0**2 + rf**2 - re**2
    
    delta = a**2 + b**2 - c**2
    if delta < 0:
        return None
        
    theta = 2 * math.atan2(-b - math.sqrt(delta), c - a)
    return theta

def ik(x, y, z):
    t1 = _calc_angle(x, y, z)
    
    cos120 = math.cos(2*math.pi/3)
    sin120 = math.sin(2*math.pi/3)
    x2 = x * cos120 + y * sin120
    y2 = -x * sin120 + y * cos120
    t2 = _calc_angle(x2, y2, z)
    
    x3 = x * cos120 - y * sin120
    y3 = x * sin120 + y * cos120
    t3 = _calc_angle(x3, y3, z)
    
    return t1, t2, t3

def fk(t1, t2, t3):
    if t1 is None or t2 is None or t3 is None: return None
    
    def get_elbow(theta, phi):
        z = -rf * math.sin(theta)
        r = R + rf * math.cos(theta)
        return r * math.sin(phi), -r * math.cos(phi), z

    p1 = get_elbow(t1, 0)
    p2 = get_elbow(t2, 2*math.pi/3)
    p3 = get_elbow(t3, 4*math.pi/3)

    x1, y1, z1 = p1
    x2, y2, z2 = p2
    x3, y3, z3 = p3

    w1 = x1**2 + y1**2 + z1**2
    w2 = x2**2 + y2**2 + z2**2
    w3 = x3**2 + y3**2 + z3**2

    dnm = (y2-y1)*x3 - (y3-y1)*x2
    a1 = (z2-z1)*(y3-y1) - (z3-z1)*(y2-y1)
    b1 = -((w2-w1)*(y3-y1) - (w3-w1)*(y2-y1))/2.0
    a2 = -(z2-z1)*x3 + (z3-z1)*x2
    b2 = ((w2-w1)*x3 - (w3-w1)*x2)/2.0

    a = a1**2 + a2**2 + dnm**2
    b = 2*(a1*b1 + a2*(b2 - y1*dnm) - z1*dnm**2)
    c = (b2 - y1*dnm)**2 + b1**2 + (z1**2 - re**2)*dnm**2
    
    delta = b**2 - 4*a*c
    if delta < 0: return None
    
    z0 = -0.5*(b + math.sqrt(delta))/a
    x0 = (a1*z0 + b1)/dnm
    y0 = (a2*z0 + b2)/dnm
    
    return x0, y0, z0