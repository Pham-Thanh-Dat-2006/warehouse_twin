"""Station coordinates and primary roles for continuous warehouse operation."""
LAYOUT_VERSION=3
ROLES={1:'putaway',2:'putaway',3:'supply',4:'supply',5:'supply',
       6:'transfer',7:'transfer',8:'transfer',9:'shipping',10:'shipping'}
ROLE_NAMES={'putaway':'Nhập kệ','supply':'Cấp sản xuất','transfer':'Chuyển sang đóng gói','shipping':'Đưa ra bãi xuất'}
RECEIVING_PORTS=((10.,29.),(14.,29.))
ASSEMBLY_IN=((3.,10.),(3.,23.))
ASSEMBLY_OUT=((48.5,10.),(48.5,23.))
PACKING_IN=((52.,8.),(52.,21.))
PACKING_OUT=((101.5,8.),(101.5,21.))
STAGING_PORTS=((111.,29.),(111.,32.5))
RACKS=[{'id':f'{side}-{row}-{bay}','side':side,'row':row,'bay':bay,
        'position':(x,52.+row*5.5),'port':(x,49.+row*5.5)}
       for row in range(5) for side,xs in (('left',(28.,37.,46.,55.)),('right',(68.,77.,86.,95.)))
       for bay,x in enumerate(xs)]
INBOUND_PARK=(-13.,16.)
INBOUND_ROUTE=[('pickup',[(-13.,16.),(-12.,16.)]),
               ('drop',[(-12.,16.),(3.,16.),(3.,29.),(6.,29.)]),
               ('park',[(6.,29.),(0.,29.),(0.,16.),(-13.,16.)])]
