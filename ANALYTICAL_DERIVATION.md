# Hand-derived Jacobian used in Tasks 1 and 2

The professor's clarification asks for taking the time derivative of forward
kinematics and implementing the resulting coefficients directly. This is
the approach used by both task controllers. Ordinary numeric evaluation of
hand-derived formulas is different from symbolic generation or numerical
differentiation.

Let c1 = cos(q1), s1 = sin(q1), q23 = q2+q3, and q234 = q2+q3+q4.

```text
r = a1*cos(q2) + d2*sin(q2) + a2*cos(q23) + le*cos(q234)
h = -a1*sin(q2) + d2*cos(q2) - a2*sin(q23) - le*sin(q234)
p = [a0+c1*r; s1*r; d1+h]
```

Applying the chain rule by hand gives:

```text
r2 = h
r3 = -a2*sin(q23) - le*sin(q234)
r4 = -le*sin(q234)
h2 = -r
h3 = -a2*cos(q23) - le*cos(q234)
h4 = -le*cos(q234)

rdot = r2*qdot2 + r3*qdot3 + r4*qdot4
hdot = h2*qdot2 + h3*qdot3 + h4*qdot4

xdot = -s1*r*qdot1 + c1*rdot
ydot =  c1*r*qdot1 + s1*rdot
zdot = hdot
```

Collect the coefficients of the four joint velocities:

```text
J = [-s1*r, c1*r2, c1*r3, c1*r4;
      c1*r, s1*r2, s1*r3, s1*r4;
         0,    h2,    h3,    h4]
pdot = J*qdot
```

Task 1 calls the last three coefficients z2, z3, z4. Task 2 stores r2:r4
in `dr` and h2:h4 in `dh`. They implement the same Jacobian.

## Manipulability derivative

For Task 2, differentiating these explicit expressions again gives the
Hessians of r and h, with rows and columns ordered q2,q3,q4:

```text
Hr = [-r, h3, h4; h3, h3, h4; h4, h4, h4]
Hh = [-h,-r3,-r4;-r3,-r3,-r4;-r4,-r4,-r4]
```

These matrices and the derivatives of sin(q1) and cos(q1) directly give
`dJ(:,:,i) = partial J / partial qi`. They are written explicitly in
`openmanipulator_task2_model.m`; MATLAB does not differentiate them.

For M = J*J' and w = sqrt(det(M)), the determinant differentiation identity
gives, at full row rank:

```text
Mi = dJi*J' + J*dJi'
gi = (w/2)*trace(M^(-1)*Mi)
   = w*trace(J'*M^(-1)*dJi)
```

The implementation evaluates this identity using a linear solve, rather
than explicitly forming the inverse. It evaluates w as the product of
J's three singular values, which equals sqrt(det(J*J')). Neither operation
generates or approximates the derivatives.

`pinv`, `svd`, matrix division, and `ode45` perform numerical linear algebra
or time integration; they are not symbolic Jacobian computation. The arm
replay loads a model for visualization and does not supply the controller's
Jacobian.

## Scope of verification

`verify_task2.m` independently compares the explicit derivatives against
finite differences at sample configurations. Neither task calls that file.
The controller always uses the analytical expressions above. The verification
file is optional development material; the submitted controller does not
need it. The professor's follow-up also permits symbolic validation, but
this implementation does not require any symbolic tools even for validation.

The repository's older symbolic dynamics-generation scripts are unrelated
to these position-control tasks and are not called by them.
