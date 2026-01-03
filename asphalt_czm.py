from abaqus import *
from abaqusConstants import *
import regionToolset, mesh

# ------------------------------------------------------------
# Geometry
# ------------------------------------------------------------
L = 1.0
hA = 0.10
hB = 0.20
hS = 0.30
H = hA + hB + hS
thickness = 0.1

mesh_sizes = [0.02, 0.01, 0.005]

# ------------------------------------------------------------
# Material properties
# ------------------------------------------------------------
E_A, nu_A = 3.0e9, 0.35
E_B, nu_B = 1.5e9, 0.35
E_S, nu_S = 1.0e9, 0.40

Kn = 1.0e12
Ks = 1.0e12
tmax = 1.0e6
GIc = 300.0

# ============================================================
# Loop over mesh sizes
# ============================================================
for h in mesh_sizes:

    model_name = 'Pavement_CZM_%g' % h
    mdb.Model(name=model_name)
    model = mdb.models[model_name]

    # --------------------------------------------------------
    # Part and partitions
    # --------------------------------------------------------
    sketch = model.ConstrainedSketch(sheetSize=2.0)
    sketch.rectangle((0.0, 0.0), (L, H))

    part = model.Part(name='Pavement',
                      dimensionality=TWO_D_PLANAR,
                      type=DEFORMABLE_BODY)
    part.BaseShell(sketch=sketch)

    part.DatumPlaneByPrincipalPlane(XYPLANE, hA)
    part.DatumPlaneByPrincipalPlane(XYPLANE, hA + hB)

    d = part.datums
    part.PartitionFaceByDatumPlane(part.faces, d[2])
    part.PartitionFaceByDatumPlane(part.faces, d[3])

    # --------------------------------------------------------
    # Materials
    # --------------------------------------------------------
    model.Material('Asphalt').Elastic(((E_A, nu_A),))
    model.Material('Base').Elastic(((E_B, nu_B),))
    model.Material('Subgrade').Elastic(((E_S, nu_S),))

    model.Material('CZM')
    model.materials['CZM'].Elastic(
        type=TRACTION,
        table=((Kn, Ks, Ks),)
    )
    model.materials['CZM'].MaxNominalStressDamageInitiation(
        table=((tmax, tmax, tmax),)
    )
    model.materials['CZM'].DamageEvolution(
        type=ENERGY,
        table=((GIc,),)
    )

    # --------------------------------------------------------
    # Sections
    # --------------------------------------------------------
    model.HomogeneousSolidSection('SecA', 'Asphalt', thickness)
    model.HomogeneousSolidSection('SecB', 'Base', thickness)
    model.HomogeneousSolidSection('SecS', 'Subgrade', thickness)
    model.CohesiveSection('SecCZM', 'CZM',
                          response=TRACTION_SEPARATION)

    # --------------------------------------------------------
    # Section assignment by layer
    # --------------------------------------------------------
    facesA, facesB, facesS = [], [], []
    for f in part.faces:
        y = f.getCentroid()[1]
        if y < hA:
            facesA.append(f)
        elif y < hA + hB:
            facesB.append(f)
        else:
            facesS.append(f)

    part.SectionAssignment(region=regionToolset.Region(faces=facesA),
                           sectionName='SecA')
    part.SectionAssignment(region=regionToolset.Region(faces=facesB),
                           sectionName='SecB')
    part.SectionAssignment(region=regionToolset.Region(faces=facesS),
                           sectionName='SecS')

    # --------------------------------------------------------
    # Mesh
    # --------------------------------------------------------
    part.seedPart(size=h)
    part.setElementType(
        regions=(part.faces,),
        elemTypes=(mesh.ElemType(CPE4, STANDARD),)
    )
    part.generateMesh()

    # --------------------------------------------------------
    # Insert cohesive elements at asphalt–base interface
    # --------------------------------------------------------
    interface_edges = []
    for e in part.edges:
        if abs(e.pointOn[0][1] - hA) < 1e-6:
            interface_edges.append(e)

    part.insertElements(edges=interface_edges,
                        elemShape=QUAD,
                        elemDeleted=ON)

    cohElems = [e for e in part.elements if e.type == 'COH2D4']
    part.Set(elements=cohElems, name='COH')

    part.setElementType(
        regions=part.sets['COH'],
        elemTypes=(mesh.ElemType(COH2D4, STANDARD),)
    )

    part.SectionAssignment(region=part.sets['COH'],
                           sectionName='SecCZM')

    # --------------------------------------------------------
    # Assembly
    # --------------------------------------------------------
    asm = model.rootAssembly
    inst = asm.Instance('PavementInst', part, dependent=ON)

    bottom_edge = []
    top_edge = []

    for e in inst.edges:
        y = e.pointOn[0][1]
        if abs(y) < 1e-6:
            bottom_edge.append(e)
        elif abs(y - H) < 1e-6:
            top_edge.append(e)

    asm.Set(edges=bottom_edge, name='BOTTOM')
    asm.Set(edges=top_edge, name='TOP')

    # --------------------------------------------------------
    # Step and boundary conditions
    # --------------------------------------------------------
    model.StaticStep('Load', 'Initial', nlgeom=ON)

    model.DisplacementBC(
        name='BC_FIX',
        createStepName='Initial',
        region=asm.sets['BOTTOM'],
        u1=0.0, u2=0.0
    )

    model.DisplacementBC(
        name='BC_LOAD',
        createStepName='Load',
        region=asm.sets['TOP'],
        u2=-0.01
    )

    # --------------------------------------------------------
    # Output
    # --------------------------------------------------------
    model.FieldOutputRequest(
        name='FOUT',
        createStepName='Load',
        variables=('S', 'U', 'SDEG', 'STATUS')
    )

    model.HistoryOutputRequest(
        name='HOUT',
        createStepName='Load',
        variables=('RF2', 'U2'),
        region=asm.sets['TOP']
    )

    # --------------------------------------------------------
    # Job
    # --------------------------------------------------------
    job_name = 'Job_CZM_%g' % h
    mdb.Job(name=job_name,
            model=model_name,
            numCpus=4,
            numDomains=4)

    mdb.jobs[job_name].submit()
    mdb.jobs[job_name].waitForCompletion()
